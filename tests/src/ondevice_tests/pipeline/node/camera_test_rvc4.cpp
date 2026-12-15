#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <chrono>
#include <string>
#include <utility>
#include <vector>

#include "depthai/capabilities/ImgFrameCapability.hpp"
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

TEST_CASE("Camera discrete FPS uses the first value for sensor and output", "[Camera][DiscreteFps]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("Requires RVC4");
    }
    const auto pairs = pipeline.getDefaultDevice()->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Requires a stereo camera");
    }
    const auto rates = GENERATE(std::vector<float>{8.f, 30.f},
                                std::vector<float>{30.f, 8.f},
                                std::vector<float>{8.f, 15.f, 30.f},
                                std::vector<float>{15.f, 30.f, 8.f},
                                std::vector<float>{30.f, 8.f, 15.f});
    CAPTURE(rates);
    auto camera = pipeline.create<dai::node::Camera>()->build(pairs.front().left);
    dai::ImgFrameCapability capability;
    capability.size.fixed({640, 400});
    capability.type = dai::ImgFrame::Type::GRAY8;
    capability.fps.discrete(rates);
    auto queue = camera->requestOutput(capability, true)->createOutputQueue(16, false);
    REQUIRE(camera->getMaxRequestedFps() == rates.front());
    pipeline.start();
    std::shared_ptr<dai::ImgFrame> first;
    std::shared_ptr<dai::ImgFrame> last;
    for(int i = 0; i < 20; ++i) {
        bool timedOut = false;
        auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(frame != nullptr);
        REQUIRE(frame->cam.fps == Catch::Approx(rates.front()));
        if(i == 2) first = frame;
        last = frame;
    }
    const auto seconds = std::chrono::duration<double>(last->getTimestampDevice() - first->getTimestampDevice()).count();
    REQUIRE(seconds > 0);
    REQUIRE(17.0 / seconds == Catch::Approx(rates.front()).epsilon(0.1));
    REQUIRE((last->getSequenceNum() - first->getSequenceNum()) / seconds == Catch::Approx(rates.front()).epsilon(0.1));
    pipeline.stop();
}

TEST_CASE("Camera discrete FPS with other outputs and sensor constraints", "[Camera][DiscreteFps]") {
    dai::Pipeline pipeline;
    auto device = pipeline.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC4) {
        SKIP("Requires RVC4");
    }
    const auto scenario = GENERATE("mixed", "inherited", "override", "isp", "sensor minimum", "fixed minimum", "invalid override");
    CAPTURE(scenario);
    const std::string selected = scenario;
    const auto pairs = device->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Requires a stereo camera");
    }
    auto socket = pairs.front().left;
    std::optional<std::pair<uint32_t, uint32_t>> resolution;
    std::optional<float> sensorFps;
    float expectedSensorFps = 8.f;
    float expectedOtherFps = 8.f;
    const bool mixed = selected == "mixed" || selected == "isp";
    if(mixed) {
        expectedSensorFps = expectedOtherFps = 15.f;
    } else if(selected == "override") {
        sensorFps = expectedSensorFps = expectedOtherFps = 30.f;
    } else if(selected == "sensor minimum" || selected == "fixed minimum" || selected == "invalid override") {
        for(const auto& feature : device->getConnectedCameraFeatures()) {
            for(const auto& config : feature.configs) {
                if(!config.hdr && !config.hfr && config.minFps > 8.f && config.minFps <= 15.f && config.maxFps >= 30.f && config.width >= 640
                   && config.height >= 400) {
                    const auto matchingModes = std::count_if(feature.configs.begin(), feature.configs.end(), [&](const auto& candidate) {
                        return !candidate.hdr && candidate.width == config.width && candidate.height == config.height;
                    });
                    if(matchingModes != 1) continue;
                    socket = feature.socket;
                    resolution = {config.width, config.height};
                    expectedSensorFps = expectedOtherFps = config.minFps;
                    break;
                }
            }
            if(resolution) break;
        }
        if(!resolution) {
            SKIP("Requires a sensor mode with minimum FPS above 8 and at most 15");
        }
        if(selected == "invalid override") {
            REQUIRE_THROWS_WITH(pipeline.create<dai::node::Camera>()->build(socket, resolution, 8.f),
                                Catch::Matchers::ContainsSubstring("Invalid sensor FPS specified"));
            return;
        }
    }
    auto camera = pipeline.create<dai::node::Camera>()->build(socket, resolution, sensorFps);
    dai::ImgFrameCapability capability;
    capability.size.fixed({640, 400});
    capability.type = dai::ImgFrame::Type::GRAY8;
    capability.ispOutput = selected == "isp";
    if(selected == "fixed minimum") {
        capability.fps.fixed(8.f);
    } else {
        capability.fps.discrete({8.f, 15.f, 30.f});
    }
    auto discreteQueue = camera->requestOutput(capability, true)->createOutputQueue(128, false);
    dai::ImgFrameCapability other;
    other.size.fixed({640, 400});
    other.type = dai::ImgFrame::Type::GRAY8;
    other.ispOutput = selected == "isp";
    if(mixed) other.fps.fixed(15.f);
    auto otherQueue = camera->requestOutput(other, true)->createOutputQueue(128, false);
    pipeline.start();
    const std::array<std::pair<std::shared_ptr<dai::MessageQueue>, float>, 2> streams = {{{discreteQueue, 8.f}, {otherQueue, expectedOtherFps}}};
    std::array<std::shared_ptr<dai::ImgFrame>, 2> first, last;
    for(int i = 0; i < 20; ++i) {
        for(size_t j = 0; j < streams.size(); ++j) {
            bool timedOut = false;
            auto frame = streams[j].first->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(frame != nullptr);
            REQUIRE(frame->cam.fps == Catch::Approx(expectedSensorFps));
            if(i == 2) first[j] = frame;
            last[j] = frame;
        }
    }
    for(size_t j = 0; j < streams.size(); ++j) {
        const auto seconds = std::chrono::duration<double>(last[j]->getTimestampDevice() - first[j]->getTimestampDevice()).count();
        REQUIRE(seconds > 0);
        REQUIRE(17.0 / seconds == Catch::Approx(streams[j].second).epsilon(0.1));
        REQUIRE((last[j]->getSequenceNum() - first[j]->getSequenceNum()) / seconds == Catch::Approx(expectedSensorFps).epsilon(0.1));
    }
    pipeline.stop();
}
