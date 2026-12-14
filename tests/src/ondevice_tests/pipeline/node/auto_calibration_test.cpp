#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

using namespace std::chrono_literals;

namespace {
constexpr std::pair<std::uint32_t, std::uint32_t> kAutoCalibrationRequiredResolution{1280u, 800u};

bool hasResolution(const std::shared_ptr<dai::Device>& device, dai::CameraBoardSocket socket, std::pair<std::uint32_t, std::uint32_t> resolution) {
    const auto features = device->getConnectedCameraFeatures();
    for(const auto& feature : features) {
        if(feature.socket != socket) continue;
        for(const auto& cfg : feature.configs) {
            if(cfg.width == resolution.first && cfg.height == resolution.second) {
                return true;
            }
        }
    }
    return false;
}

dai::Pipeline makePipeline(const std::shared_ptr<dai::Device>& device, std::shared_ptr<dai::node::AutoCalibration>& autoCalibration) {
    // Construct pipeline bound to the device
    dai::Pipeline p(device);

    // Cameras via .build(socket)
    auto camLeft = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution);
    auto camRight = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution);

    autoCalibration = p.create<dai::node::AutoCalibration>()->build(camLeft, camRight);

    return p;
}
}  // namespace

TEST_CASE("AutoCalibration: runs on the host by default, on the device only on RVC4") {
    auto device = std::make_shared<dai::Device>();
    if(!hasResolution(device, dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution)
       || !hasResolution(device, dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution)) {
        SKIP("Skipping AutoCalibration test: CAM_B/C does not advertise 1280x800 required by AutoCalibration.");
    }

    std::shared_ptr<dai::node::AutoCalibration> autoCalibration;
    auto pipeline = makePipeline(device, autoCalibration);
    REQUIRE(autoCalibration->runOnHost());

    if(device->getPlatform() != dai::Platform::RVC4) {
        REQUIRE_THROWS(autoCalibration->setRunOnHost(false));
        REQUIRE(autoCalibration->runOnHost());
        return;
    }

    // On the device the whole chain runs in the firmware: only the result crosses the link. The config has to
    // arrive with the properties, a default one would flash the EEPROM.
    autoCalibration->setRunOnHost(false);
    REQUIRE_FALSE(autoCalibration->runOnHost());
    autoCalibration->initialConfig = std::make_shared<dai::AutoCalibrationConfig>(dai::AutoCalibrationConfig::ON_START, 10, 0.9f, 0.7f, 2, 10, 2, false);
    const auto eepromBefore = device->readCalibrationRaw();
    auto output = autoCalibration->output.createOutputQueue();

    pipeline.start();
    bool timedOut = false;
    // ON_START always reports once: the applied calibration, or the last candidate after maxIterations.
    auto result = output->get<dai::AutoCalibrationResult>(180s, timedOut);
    // Give a wrongly requested flash the time to happen before the EEPROM is compared.
    std::this_thread::sleep_for(2s);
    const auto eepromAfter = device->readCalibrationRaw();
    pipeline.stop();
    pipeline.wait();

    REQUIRE_FALSE(timedOut);
    REQUIRE(result != nullptr);
    REQUIRE(eepromAfter == eepromBefore);
}

TEST_CASE("AutoCalibration: Do not crash") {
    std::vector<dai::AutoCalibrationConfig> configs = {dai::AutoCalibrationConfig{dai::AutoCalibrationConfig::ON_START, 10, 0.9f, 0.7f, 20, 20, 2, false},
                                                       dai::AutoCalibrationConfig{dai::AutoCalibrationConfig::CONTINUOUS, 10, 0.9f, 0.7f, 20, 20, 2, false},
                                                       dai::AutoCalibrationConfig{dai::AutoCalibrationConfig::CONTINUOUS, 0, 0.9f, 0.7f, 20, 20, 2, false}};
    for(const auto& config : configs) {
        auto device = std::make_shared<dai::Device>();
        REQUIRE(device != nullptr);

        if(!hasResolution(device, dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution)
           || !hasResolution(device, dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution)) {
            SKIP("Skipping AutoCalibration test: CAM_B/C does not advertise 1280x800 required by AutoCalibration.");
        }

        std::atomic<bool> sawUnsupportedResolutionWarning{false};
        device->setLogLevel(dai::LogLevel::WARN);
        device->addLogCallback([&](const dai::LogMessage& m) {
            if(m.level >= dai::LogLevel::WARN && m.payload.find("supports only sensors with 1280x800 resolution") != std::string::npos) {
                sawUnsupportedResolutionWarning = true;
            }
        });

        std::shared_ptr<dai::node::AutoCalibration> autoCalibration;
        auto pipeline = makePipeline(device, autoCalibration);
        REQUIRE(autoCalibration);
        autoCalibration->initialConfig = std::make_shared<dai::AutoCalibrationConfig>(config);

        // Queues
        auto output = autoCalibration->output.createOutputQueue();

        pipeline.start();

        std::this_thread::sleep_for(10s);

        pipeline.stop();
        pipeline.wait();

        REQUIRE_FALSE(sawUnsupportedResolutionWarning);
    }
}

TEST_CASE("AutoCalibration: an undrained blocking queue on one camera does not stall the other camera") {
    auto device = std::make_shared<dai::Device>();
    if(!hasResolution(device, dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution)
       || !hasResolution(device, dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution)) {
        SKIP("Skipping AutoCalibration test: CAM_B/C does not advertise 1280x800 required by AutoCalibration.");
    }

    constexpr float fps = 30.f;
    dai::Pipeline pipeline(device);
    auto camLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution, fps);
    auto camRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution, fps);
    pipeline.create<dai::node::AutoCalibration>()->build(camLeft, camRight);
    auto blockedQueue = camLeft->requestOutput({640, 400})->createOutputQueue(4, true);  // Never drained
    auto rightQueue = camRight->requestOutput({640, 400})->createOutputQueue(4, false);

    pipeline.start();
    const auto countRightFrames = [&](std::chrono::seconds duration) {
        int frames = 0;
        const auto end = std::chrono::steady_clock::now() + duration;
        while(std::chrono::steady_clock::now() < end) {
            bool timedOut = false;
            if(rightQueue->get<dai::ImgFrame>(100ms, timedOut)) ++frames;
        }
        return frames;
    };
    countRightFrames(3s);  // Long enough for the blocked queue to fill
    constexpr auto window = 2s;
    const int framesAfterStall = countRightFrames(window);
    pipeline.stop();
    pipeline.wait();

    REQUIRE(framesAfterStall >= int(fps * window.count() / 2));  // at least half the frame rate; 0 while stalled
}
