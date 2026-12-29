#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <depthai/depthai.hpp>
#include <iomanip>
#include <memory>
#include <sstream>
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
    const bool runOnHost = GENERATE(true, false);
    CAPTURE(runOnHost);
    auto device = std::make_shared<dai::Device>();
    if(!hasResolution(device, dai::CameraBoardSocket::CAM_B, kAutoCalibrationRequiredResolution)
       || !hasResolution(device, dai::CameraBoardSocket::CAM_C, kAutoCalibrationRequiredResolution)) {
        SKIP("Skipping AutoCalibration test: CAM_B/C does not advertise 1280x800 required by AutoCalibration.");
    }

    std::shared_ptr<dai::node::AutoCalibration> autoCalibration;
    auto pipeline = makePipeline(device, autoCalibration);
    REQUIRE(autoCalibration->runOnHost());

    if(runOnHost) {
        // Without a sleep between the updates, the stop below comes while the node works on the next one.
        autoCalibration->initialConfig = std::make_shared<dai::AutoCalibrationConfig>(dai::AutoCalibrationConfig::CONTINUOUS, 0, 0.9f, 0.7f, 1, 5, 2, false);
    } else {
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
    }
    const auto eepromBefore = device->readCalibrationRaw();
    auto output = autoCalibration->output.createOutputQueue();

    pipeline.start();
    bool timedOut = false;
    // Each update reports once: the applied calibration, or the last candidate after maxIterations.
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
