#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

// IMU start-up and streaming under load. IMU faults that depend on timing (a race at IMU
// start-up, late service of the IMU when the device is busy) do not show in a short run of
// an IMU-only pipeline. These tests start the IMU together with other nodes many times, keep
// the device busy, and stall the host reader, and they measure the IMU stream in each case.

namespace {

using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;

constexpr float kImuRateHz = 200.0f;
// A healthy IMU sends its first report 0.1-0.3 s after the pipeline start.
constexpr auto kFirstReportTimeout = 2s;
constexpr double kMinRateFraction = 0.9;
// Longest acceptable interval between two reports of one sensor (20 periods at 200 Hz)
constexpr double kMaxIntervalMs = 100.0;
// Mean time from the report timestamp to the host (about 20-35 ms on USB)
constexpr double kMaxMeanLatencyMs = 100.0;

int envInt(const char* name, int fallback) {
    const char* value = std::getenv(name);
    if(value == nullptr || *value == '\0') return fallback;
    return std::max(1, std::atoi(value));
}

// Keeps a device CPU busy: a Script node in a loop with short sleeps
constexpr const char* kBusyScript = R"(
import time
while True:
    x = 0
    for i in range(30000):
        x += i
    time.sleep(0.002)
)";

// Reads frames on the device and drops them
constexpr const char* kSinkScript = R"(
while True:
    node.io['in'].get()
)";

struct SensorStats {
    int64_t reports = 0;
    int64_t nonIncreasing = 0;  // device timestamp did not increase
    int64_t sequenceGaps = 0;   // skipped sequence numbers (information only: some IMUs skip numbers)
    double maxIntervalMs = 0.0;
    double maxLatencyMs = 0.0;
    double latencySumMs = 0.0;
    std::vector<double> intervalsMs;
    std::optional<SteadyClock::time_point> first;
    std::optional<SteadyClock::time_point> last;
    std::optional<int32_t> lastSequence;

    void add(const dai::IMUReport& report, SteadyClock::time_point receivedAt) {
        const auto ts = report.getTimestampDevice();
        // The sensor has no report in this packet
        if(ts.time_since_epoch().count() == 0) return;
        // The same report again
        if(lastSequence && *lastSequence == report.sequence && last && *last == ts) return;

        if(last) {
            const double intervalMs = std::chrono::duration<double, std::milli>(ts - *last).count();
            if(intervalMs <= 0.0) {
                ++nonIncreasing;
            } else {
                intervalsMs.push_back(intervalMs);
                maxIntervalMs = std::max(maxIntervalMs, intervalMs);
            }
        }
        if(lastSequence && report.sequence > *lastSequence + 1) sequenceGaps += report.sequence - *lastSequence - 1;

        const double latencyMs = std::chrono::duration<double, std::milli>(receivedAt - report.getTimestamp()).count();
        latencySumMs += latencyMs;
        maxLatencyMs = std::max(maxLatencyMs, latencyMs);

        if(!first) first = ts;
        last = ts;
        lastSequence = report.sequence;
        ++reports;
    }

    // Sample rate over the time span of the received reports
    double meanLatencyMs() const {
        return reports > 0 ? latencySumMs / static_cast<double>(reports) : 0.0;
    }

    double rateHz() const {
        if(reports < 2 || !first || !last) return 0.0;
        const double spanS = std::chrono::duration<double>(*last - *first).count();
        return spanS > 0.0 ? static_cast<double>(reports - 1) / spanS : 0.0;
    }

    double percentileIntervalMs(double fraction) const {
        if(intervalsMs.empty()) return 0.0;
        auto sorted = intervalsMs;
        const auto index = static_cast<size_t>(fraction * static_cast<double>(sorted.size() - 1));
        std::nth_element(sorted.begin(), sorted.begin() + static_cast<std::ptrdiff_t>(index), sorted.end());
        return sorted[index];
    }

    std::string summary() const {
        std::ostringstream out;
        out << std::fixed << std::setprecision(1) << reports << " reports, " << rateHz() << " Hz, max interval " << maxIntervalMs << " ms, p99 interval "
            << percentileIntervalMs(0.99) << " ms, sequence gaps " << sequenceGaps << ", non-increasing " << nonIncreasing << ", latency mean "
            << meanLatencyMs() << " ms max " << maxLatencyMs << " ms";
        return out.str();
    }
};

struct ImuRun {
    std::optional<double> startCallS;  // time in Pipeline::start()
    std::optional<double> firstReportS;
    SensorStats accelerometer;
    SensorStats gyroscope;

    void add(const dai::IMUData& data, SteadyClock::time_point receivedAt) {
        for(const auto& packet : data.packets) {
            accelerometer.add(packet.acceleroMeter, receivedAt);
            gyroscope.add(packet.gyroscope, receivedAt);
        }
    }
};

// Collects IMU warnings and errors from the device log
class ImuLogWatch {
   public:
    explicit ImuLogWatch(const std::shared_ptr<dai::Device>& device) : device(device) {
        device->setLogLevel(dai::LogLevel::WARN);
        callbackId = device->addLogCallback([this](dai::LogMessage message) {
            if(message.nodeIdName.rfind("IMU", 0) != 0 || message.level < dai::LogLevel::ERR) return;
            std::lock_guard<std::mutex> lock(mutex);
            errors.push_back(message.nodeIdName + ": " + message.payload);
        });
    }
    ~ImuLogWatch() {
        device->removeLogCallback(callbackId);
    }
    ImuLogWatch(const ImuLogWatch&) = delete;
    ImuLogWatch& operator=(const ImuLogWatch&) = delete;

    std::vector<std::string> get() {
        std::lock_guard<std::mutex> lock(mutex);
        return errors;
    }

   private:
    std::shared_ptr<dai::Device> device;
    int callbackId = -1;
    std::mutex mutex;
    std::vector<std::string> errors;
};

enum class Load { START, HEAVY };

std::shared_ptr<dai::MessageQueue> addImu(dai::Pipeline& pipeline, unsigned queueSize) {
    auto imu = pipeline.create<dai::node::IMU>();
    imu->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, kImuRateHz);
    imu->enableIMUSensor(dai::IMUSensor::GYROSCOPE_RAW, kImuRateHz);
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);
    // Blocking: the host does not drop IMU messages
    return imu->out.createOutputQueue(queueSize, true);
}

void consumeOnDevice(dai::Pipeline& pipeline, dai::Node::Output& output) {
    auto benchmark = pipeline.create<dai::node::BenchmarkIn>();
    benchmark->setRunOnHost(false);
    benchmark->logReportsAsWarnings(false);
    output.link(benchmark->input);
}

// Adds nodes that start together with the IMU and keep the device busy. All frames stay on
// the device, so the link bandwidth does not limit the load.
void addLoad(dai::Pipeline& pipeline, const std::shared_ptr<dai::Device>& device, Load load) {
    const bool rvc2 = device->getPlatform() == dai::Platform::RVC2;
    const float fps = load == Load::HEAVY ? 30.0f : 15.0f;

    std::map<dai::CameraBoardSocket, std::shared_ptr<dai::node::Camera>> monoCameras;
    std::shared_ptr<dai::node::Camera> colorCamera;
    for(const auto& feature : device->getConnectedCameraFeatures()) {
        const auto& types = feature.supportedTypes;
        const bool isColor = std::find(types.begin(), types.end(), dai::CameraSensorType::COLOR) != types.end();
        const bool isMono = std::find(types.begin(), types.end(), dai::CameraSensorType::MONO) != types.end();
        if(isColor && colorCamera == nullptr) {
            colorCamera = pipeline.create<dai::node::Camera>()->build(feature.socket);
        } else if(isColor || isMono) {
            monoCameras.emplace(feature.socket, pipeline.create<dai::node::Camera>()->build(feature.socket));
        }
    }

    if(colorCamera != nullptr) {
        // Color frames -> ImageManip crop -> Script reader
        const uint32_t width = std::min(1280u, colorCamera->getMaxWidth()) / 32 * 32;
        const uint32_t height = std::min(800u, colorCamera->getMaxHeight()) / 8 * 8;
        auto* color = colorCamera->requestOutput({width, height}, dai::ImgFrame::Type::BGR888p, dai::ImgResizeMode::CROP, fps);
        REQUIRE(color != nullptr);
        auto crop = pipeline.create<dai::node::ImageManip>();
        crop->setRunOnHost(false);
        crop->initialConfig->addCrop(0, height / 3, width, height / 3);
        crop->setMaxOutputFrameSize(static_cast<int>(width * (height / 3) * 3));
        crop->inputImage.setBlocking(false);
        crop->inputImage.setMaxSize(1);
        color->link(crop->inputImage);

        auto reader = pipeline.create<dai::node::Script>();
        if(rvc2) reader->setProcessor(dai::ProcessorType::LEON_MSS);
        reader->setScript(kSinkScript);
        reader->inputs["in"].setBlocking(false);
        reader->inputs["in"].setMaxSize(1);
        crop->out.link(reader->inputs["in"]);

        if(load == Load::HEAVY) {
            auto* video = colorCamera->requestOutput({width, std::min(720u, height)}, dai::ImgFrame::Type::NV12, dai::ImgResizeMode::CROP, fps);
            REQUIRE(video != nullptr);
            auto encoder = pipeline.create<dai::node::VideoEncoder>()->build(*video);
            encoder->setDefaultProfilePreset(fps, dai::VideoEncoderProperties::Profile::H265_MAIN);
            consumeOnDevice(pipeline, encoder->out);
        }
    }

    const auto stereoPairs = device->getStereoPairs();
    const bool useStereo =
        load == Load::HEAVY && !stereoPairs.empty() && monoCameras.count(stereoPairs.front().left) != 0 && monoCameras.count(stereoPairs.front().right) != 0;
    if(useStereo) {
        const auto& pair = stereoPairs.front();
        auto* left = monoCameras.at(pair.left)->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, fps);
        auto* right = monoCameras.at(pair.right)->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, fps);
        REQUIRE(left != nullptr);
        REQUIRE(right != nullptr);
        auto stereo = pipeline.create<dai::node::StereoDepth>()->build(*left, *right);
        stereo->setLeftRightCheck(true);
        consumeOnDevice(pipeline, stereo->depth);
    }
    for(const auto& [socket, camera] : monoCameras) {
        if(useStereo && (socket == stereoPairs.front().left || socket == stereoPairs.front().right)) continue;
        auto* output = camera->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, fps);
        REQUIRE(output != nullptr);
        consumeOnDevice(pipeline, *output);
    }

    // Busy loops on both RVC2 CPUs; on other platforms the Script runs on the default processor
    const std::vector<std::optional<dai::ProcessorType>> busyProcessors =
        rvc2 ? std::vector<std::optional<dai::ProcessorType>>{dai::ProcessorType::LEON_CSS, dai::ProcessorType::LEON_MSS}
             : std::vector<std::optional<dai::ProcessorType>>{std::nullopt};
    for(const auto& processor : busyProcessors) {
        auto busy = pipeline.create<dai::node::Script>();
        if(processor) busy->setProcessor(*processor);
        busy->setScript(kBusyScript);
    }
}

void skipWithoutImu(const std::shared_ptr<dai::Device>& device) {
    const auto imuName = device->getConnectedIMU();
    if(imuName.empty() || imuName == "NONE") SKIP("Device has no IMU");
}

// Reads the IMU queue until the deadline. Records when the first report came.
void readImu(dai::MessageQueue& queue, ImuRun& run, SteadyClock::time_point start, SteadyClock::time_point deadline) {
    while(SteadyClock::now() < deadline) {
        bool timedOut = false;
        const auto data = queue.get<dai::IMUData>(100ms, timedOut);
        if(timedOut || data == nullptr) continue;
        const auto now = SteadyClock::now();
        if(!run.firstReportS) run.firstReportS = std::chrono::duration<double>(now - start).count();
        run.add(*data, now);
    }
}

void report(const std::string& title, const ImuRun& run) {
    std::cout << "IMU [" << title << "] " << std::fixed << std::setprecision(3);
    if(run.startCallS) std::cout << "start() " << *run.startCallS << " s, ";
    std::cout << "first report after " << run.firstReportS.value_or(-1.0) << " s\n"
              << "  accelerometer: " << run.accelerometer.summary() << "\n"
              << "  gyroscope:     " << run.gyroscope.summary() << std::endl;
}

void requireHealthyStream(const ImuRun& run, std::vector<std::string> imuErrors) {
    INFO("IMU errors in the device log: " << imuErrors.size() << (imuErrors.empty() ? "" : " (first: " + imuErrors.front() + ")"));
    REQUIRE(run.firstReportS.has_value());
    REQUIRE(*run.firstReportS <= std::chrono::duration<double>(kFirstReportTimeout).count());
    for(const auto* sensor : {&run.accelerometer, &run.gyroscope}) {
        INFO(sensor->summary());
        CHECK(sensor->rateHz() >= kMinRateFraction * kImuRateHz);
        CHECK(sensor->nonIncreasing == 0);
        CHECK(sensor->maxIntervalMs <= kMaxIntervalMs);
        CHECK(sensor->meanLatencyMs() <= kMaxMeanLatencyMs);
    }
    CHECK(imuErrors.empty());
}

}  // namespace

TEST_CASE("IMU starts each time together with camera, ImageManip and Script nodes", "[imu][stress]") {
    const int cycles = envInt("DEPTHAI_TEST_IMU_START_CYCLES", 5);
    const auto streamTime = 5s;

    for(int cycle = 1; cycle <= cycles; ++cycle) {
        INFO("start " << cycle << " of " << cycles);
        // The device reboots after the pipeline closes. A USB device can fail to boot when it is opened again at once.
        if(cycle > 1) std::this_thread::sleep_for(3s);
        dai::Pipeline pipeline;
        const auto device = pipeline.getDefaultDevice();
        REQUIRE(device != nullptr);
        skipWithoutImu(device);
        ImuLogWatch logWatch(device);

        auto imuQueue = addImu(pipeline, 64);
        addLoad(pipeline, device, Load::START);

        const auto beforeStart = SteadyClock::now();
        pipeline.start();
        const auto start = SteadyClock::now();
        ImuRun run;
        run.startCallS = std::chrono::duration<double>(start - beforeStart).count();
        // Wait for the first report, then measure a fixed time span of streaming
        readImu(*imuQueue, run, start, start + kFirstReportTimeout);
        if(run.firstReportS) readImu(*imuQueue, run, start, SteadyClock::now() + streamTime);
        report("start " + std::to_string(cycle), run);

        REQUIRE(pipeline.isRunning());
        REQUIRE_FALSE(device->hasCrashed());
        requireHealthyStream(run, logWatch.get());
        pipeline.stop();
        pipeline.wait();
    }
}

TEST_CASE("IMU keeps the requested rate under heavy device load", "[imu][stress][performance]") {
    const auto duration = std::chrono::seconds(envInt("DEPTHAI_TEST_IMU_LOAD_SECONDS", 30));

    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    REQUIRE(device != nullptr);
    skipWithoutImu(device);
    ImuLogWatch logWatch(device);

    auto imuQueue = addImu(pipeline, 64);
    addLoad(pipeline, device, Load::HEAVY);

    const auto beforeStart = SteadyClock::now();
    pipeline.start();
    const auto start = SteadyClock::now();
    ImuRun run;
    run.startCallS = std::chrono::duration<double>(start - beforeStart).count();
    readImu(*imuQueue, run, start, start + duration);
    report("heavy load", run);

    REQUIRE(pipeline.isRunning());
    REQUIRE_FALSE(device->hasCrashed());
    requireHealthyStream(run, logWatch.get());
    pipeline.stop();
    pipeline.wait();
}

TEST_CASE("IMU stream continues after the host stops reading for a time", "[imu][stress]") {
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    REQUIRE(device != nullptr);
    skipWithoutImu(device);
    ImuLogWatch logWatch(device);

    // Small blocking queue: when the host does not read, the device cannot send
    auto imuQueue = addImu(pipeline, 4);
    addLoad(pipeline, device, Load::START);

    const auto beforeStart = SteadyClock::now();
    pipeline.start();
    const auto start = SteadyClock::now();
    ImuRun before;
    before.startCallS = std::chrono::duration<double>(start - beforeStart).count();
    readImu(*imuQueue, before, start, start + 3s);
    report("before host stall", before);
    REQUIRE(before.firstReportS.has_value());

    std::this_thread::sleep_for(3s);

    // Old messages that waited in the queues come first. Discard 1 s, then measure.
    const auto resumed = SteadyClock::now();
    ImuRun discarded;
    readImu(*imuQueue, discarded, resumed, resumed + 1s);
    report("first second after host stall (backlog)", discarded);
    ImuRun after;
    const auto measureStart = SteadyClock::now();
    readImu(*imuQueue, after, measureStart, measureStart + 5s);
    report("after host stall", after);

    REQUIRE(pipeline.isRunning());
    REQUIRE_FALSE(device->hasCrashed());
    requireHealthyStream(after, logWatch.get());
    pipeline.stop();
    pipeline.wait();
}
