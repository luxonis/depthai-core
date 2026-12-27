#include <algorithm>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstdio>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

TEST_CASE("Camera: undistorted output uses the GPU, or falls back to the CPU") {
    constexpr uint32_t kWidth = 1280;
    constexpr uint32_t kHeight = 800;
    constexpr auto kFrameTimeout = std::chrono::seconds(10);
    const std::string kBackendLog = "Undistortion backend: ";

    // Declared before the pipeline, so that it outlives the device and its log callback.
    // Only the log thread writes it. The test reads it after removeLogCallback(), which waits for a running callback.
    std::vector<std::string> backends;

    dai::Pipeline p;
    auto device = p.getDefaultDevice();
    REQUIRE(device->getPlatform() == dai::Platform::RVC4);
    // The camera resizer undistorts on the GPU when there is one, else on the CPU (the HW backend cannot undistort)
    const std::string expectedBackend = device->hasGPU() ? "GPU" : "CPU";
    INFO("Expected undistortion backend: " << expectedBackend);

    // The backend is logged at debug level. Collect it in the callback, but do not print the debug logs
    device->setLogLevel(dai::LogLevel::DEBUG);
    device->setLogOutputLevel(dai::LogLevel::WARN);
    const int callbackId = device->addLogCallback([&](dai::LogMessage message) {
        const auto pos = message.payload.find(kBackendLog);
        if(pos == std::string::npos) return;
        backends.push_back(message.payload.substr(pos + kBackendLog.size()));
    });

    auto camera = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto* output = camera->requestOutput(std::make_pair(kWidth, kHeight), dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, 30.0f, true);
    REQUIRE(output != nullptr);
    auto queue = output->createOutputQueue();
    p.start();

    for(int i = 0; i < 10; i++) {
        bool timedOut = false;
        auto frame = queue->get<dai::ImgFrame>(kFrameTimeout, timedOut);
        if(timedOut) FAIL("Frame timeout: no frame " << i << " from the camera in " << kFrameTimeout.count() << " s");
        REQUIRE(frame != nullptr);
        REQUIRE(frame->getWidth() == kWidth);
        REQUIRE(frame->getHeight() == kHeight);
    }
    p.stop();
    p.wait();
    device->removeLogCallback(callbackId);

    REQUIRE(!backends.empty());
    for(const auto& backend : backends) {
        REQUIRE(backend == expectedBackend);
    }
}

TEST_CASE("Camera: nine outputs and the raw output on one sensor") {
    constexpr float kFps = 10.0f;
    constexpr int kFramesPerOutput = 10;
    constexpr auto kFrameTimeout = std::chrono::seconds(10);
    // Small outputs keep the host link out of the test. The raw output is counted on the device for the same reason
    const std::vector<std::pair<uint32_t, uint32_t>> kSizes = {
        {320, 240}, {352, 264}, {384, 288}, {416, 312}, {448, 336}, {480, 360}, {512, 384}, {544, 408}, {576, 432}};

    dai::Pipeline p;
    auto device = p.getDefaultDevice();
    REQUIRE(device->getPlatform() == dai::Platform::RVC4);

    auto camera = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A, std::nullopt, kFps);
    std::vector<std::shared_ptr<dai::MessageQueue>> queues;
    for(const auto& size : kSizes) {
        auto* output = camera->requestOutput(size, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, kFps);
        REQUIRE(output != nullptr);
        queues.push_back(output->createOutputQueue(4, false));
    }
    auto rawCounter = p.create<dai::node::BenchmarkIn>();
    rawCounter->setRunOnHost(false);
    rawCounter->sendReportEveryNMessages(kFramesPerOutput);
    camera->raw.link(rawCounter->input);
    auto rawReports = rawCounter->report.createOutputQueue();
    const auto osVersion = device->getOSVersion();
    if(dai::Version(osVersion) < dai::Version(1, 53, 0)) {
        // Older OS versions run max. 3 outputs per sensor, the raw output included: the pipeline doesn't start
        INFO("The device runs OS " << osVersion);
        REQUIRE_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("Update the OS"));
        return;
    }
    p.start();

    // Every output delivers frames of its size. Reading the outputs in turn keeps each queue at the frame rate, so the
    // outputs share sequence numbers: they are views of the same sensor frames
    std::vector<std::set<int64_t>> sequenceNumbers(kSizes.size());
    for(int n = 0; n < kFramesPerOutput; n++) {
        for(size_t i = 0; i < kSizes.size(); i++) {
            bool timedOut = false;
            auto frame = queues[i]->get<dai::ImgFrame>(kFrameTimeout, timedOut);
            if(timedOut) FAIL("No frame " << n << " on output " << i << " in " << kFrameTimeout.count() << " s");
            REQUIRE(frame->getWidth() == kSizes[i].first);
            REQUIRE(frame->getHeight() == kSizes[i].second);
            sequenceNumbers[i].insert(frame->getSequenceNum());
        }
    }
    // The first report includes the start of the stream, the second one shows the rate it keeps
    std::shared_ptr<dai::BenchmarkReport> rawReport;
    for(int report = 0; report < 2; report++) {
        bool timedOut = false;
        rawReport = rawReports->get<dai::BenchmarkReport>(kFrameTimeout, timedOut);
        if(timedOut) FAIL("No report of " << kFramesPerOutput << " raw frames in " << kFrameTimeout.count() << " s");
    }
    REQUIRE(rawReport->fps > 0.8f * kFps);

    for(size_t i = 1; i < kSizes.size(); i++) {
        std::vector<int64_t> common;
        std::set_intersection(
            sequenceNumbers[0].begin(), sequenceNumbers[0].end(), sequenceNumbers[i].begin(), sequenceNumbers[i].end(), std::back_inserter(common));
        INFO("Output " << i << " shares no sequence number with output 0");
        REQUIRE(!common.empty());
    }
}

TEST_CASE("Camera: closes its threads when the pipeline stops on the device") {
    std::promise<void> threadsClosed;
    dai::Pipeline p;
    auto device = p.getDefaultDevice();
    auto camera = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A, std::nullopt, 30.0f);
    auto script = p.create<dai::node::Script>();
    script->inputs["in"].setBlocking(true);
    script->inputs["in"].setMaxSize(1);
    camera->requestFullResolutionOutput(std::nullopt, 10.0f)->link(script->inputs["in"]);
    script->setScript(R"(
import os, time
node.inputs['in'].get()
time.sleep(1)
nodeThread = min(int(t) for t in os.listdir('/proc/self/task') if open(f'/proc/self/task/{t}/comm').read().startswith('Camera('))
node.stopPipeline()
while os.path.exists(f'/proc/self/task/{nodeThread}'): time.sleep(0.1)
node.warn('THREADS CLOSED')
)");
    device->addLogCallback([&](const dai::LogMessage& message) {
        if(message.payload == "THREADS CLOSED") threadsClosed.set_value();
    });
    p.build();
    REQUIRE(device->startPipeline(p));
    REQUIRE(threadsClosed.get_future().wait_for(std::chrono::seconds(30)) == std::future_status::ready);
}

TEST_CASE("Camera: the camera driver logs every frame only at debug level") {
    const auto level = GENERATE(dai::LogLevel::WARN, dai::LogLevel::DEBUG, dai::LogLevel::INFO);
    std::promise<std::pair<int, int>> linesPromise;
    std::atomic<int> frames{0};
    dai::Pipeline p;
    auto device = p.getDefaultDevice();
    device->setLogLevel(level);
    auto camera = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A, std::nullopt, 30.0f);
    auto queue = camera->requestOutput({640, 400})->createOutputQueue(1, false);
    queue->addCallback([&]() { frames++; });
    auto script = p.create<dai::node::Script>();
    script->setScript(R"(
import ctypes, os, subprocess, time
time.sleep(3)
since = time.strftime('%m-%d %H:%M:%S.000')
for priority, tag in ((6, b'CamX'), (4, b'other-tag')):
    ctypes.CDLL(None).__android_log_buf_write(0, priority, tag, b'must pass')
time.sleep(2)
log = subprocess.run(['logcat', '-d', '-v', 'threadtime'], capture_output=True, text=True, errors='replace', check=True).stdout
lines = [line for line in log.splitlines() if line >= since and line.split()[2:3] == [str(os.getpid())]]
perFrame = [line for line in lines if '[CORE_CFG]' in line or '[REQMAP' in line]
passed = [line for line in lines if line.endswith('must pass')]
node.critical(f'DRIVER LINES {len(perFrame)} {len(passed)}')
)");
    device->addLogCallback([&](const dai::LogMessage& message) {
        int perFrame = 0;
        int passed = 0;
        if(std::sscanf(message.payload.c_str(), "DRIVER LINES %d %d", &perFrame, &passed) == 2) linesPromise.set_value({perFrame, passed});
    });
    p.start();
    auto lines = linesPromise.get_future();
    REQUIRE(lines.wait_for(std::chrono::seconds(30)) == std::future_status::ready);
    REQUIRE(frames > 60);
    const auto [perFrame, passed] = lines.get();
    REQUIRE(passed == 2);
    if(level == dai::LogLevel::DEBUG) {
        REQUIRE(perFrame > 30);
    } else {
        REQUIRE(perFrame == 0);
    }
}
