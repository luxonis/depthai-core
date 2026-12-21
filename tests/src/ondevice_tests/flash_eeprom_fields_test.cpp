#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <depthai/depthai.hpp>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

// Nodes
#include "depthai/common/CameraBoardSocket.hpp"

class EepromRestoreGuard {
   public:
    explicit EepromRestoreGuard(std::shared_ptr<dai::Device> dev)
        : device(std::move(dev)), deviceInfo(device->getDeviceInfo()), factoryCalib(device->readCalibration()) {}

    ~EepromRestoreGuard() {
        try {
            if(device && !device->isClosed()) {
                device->flashCalibration(factoryCalib);
            } else {
                dai::Device reopened(deviceInfo);
                reopened.flashCalibration(factoryCalib);
            }
        } catch(const std::exception& e) {
            std::cerr << "[EEPROM RESTORE FAILED] " << e.what() << std::endl;
        }
    }

   private:
    std::shared_ptr<dai::Device> device;
    dai::DeviceInfo deviceInfo;
    dai::CalibrationHandler factoryCalib;
};

TEST_CASE("EEPROM modify + round-trip") {
    auto device = std::make_shared<dai::Device>();
    REQUIRE(device != nullptr);

    // Always restore
    EepromRestoreGuard restore(device);

    //
    // 1. Read the factory EEPROM
    //
    dai::CalibrationHandler factoryCalib = device->readCalibration();
    dai::EepromData eeprom = factoryCalib.getEepromData();

    //
    // 2. Modify ONLY allowed fields
    //
    eeprom.housingExtrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;
    eeprom.housingExtrinsics.translation = {1.f, 2.f, 3.f};
    eeprom.housingExtrinsics.specTranslation = {1.f, 2.f, 3.f};

    eeprom.housingExtrinsics.rotationMatrix = {{1.f, 1.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};

    //
    // 3. Repack
    //
    dai::CalibrationHandler modifiedCalib(eeprom);

    //
    // 4. Flash — ALLOWED because we didn't touch protected fields
    //
    REQUIRE_NOTHROW(device->flashCalibration(modifiedCalib));

    //
    // 5. Read back and test
    //
    auto readBack = device->readCalibration();
    auto eeprom2 = readBack.getEepromData();

    REQUIRE(eeprom2.housingExtrinsics.translation.x == Catch::Approx(1.f));
    REQUIRE(eeprom2.housingExtrinsics.translation.y == Catch::Approx(2.f));
    REQUIRE(eeprom2.housingExtrinsics.translation.z == Catch::Approx(3.f));

    REQUIRE(eeprom2.housingExtrinsics.toCameraSocket == dai::CameraBoardSocket::CAM_B);

    std::vector<std::vector<float>> expected = {{1.f, 1.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};

    for(int r = 0; r < 3; r++)
        for(int c = 0; c < 3; c++) REQUIRE(eeprom2.housingExtrinsics.rotationMatrix[r][c] == Catch::Approx(expected[r][c]));
}

TEST_CASE("RVC4 stores a flashed distortion refinement until a calibration without one is flashed") {
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Only RVC4 stores refinements");
    EepromRestoreGuard restore(device);
    auto calibration = device->readCalibration();
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-1, -1, 1, 1};
    for(int i = 0; i < 32; ++i) refinement.coefficients.push_back(0.001 * i);
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);

    device->flashCalibration(calibration);
    const auto stored = device->readCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    REQUIRE(stored.has_value());
    CHECK(stored->nx == refinement.nx);
    CHECK(stored->gridBounds == refinement.gridBounds);
    CHECK(stored->coefficients == refinement.coefficients);

    calibration.clearDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    device->flashCalibration(calibration);
    CHECK_FALSE(device->readCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());
}

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
TEST_CASE("DynamicCalibration flashes a calibration with distortion refinements as before and keeps them at runtime") {
    using namespace std::chrono_literals;
    auto device = std::make_shared<dai::Device>();
    // Constructed before the pipeline so EEPROM restoration runs after pipeline.stop()/wait() and cannot race a late queued flash.
    EepromRestoreGuard restore(device);
    dai::Pipeline pipeline(device);
    auto dynamicCalibration = pipeline.create<dai::node::DynamicCalibration>();
    const auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    const auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    left->requestFullResolutionOutput(dai::ImgFrame::Type::NV12)->link(dynamicCalibration->left);
    right->requestFullResolutionOutput(dai::ImgFrame::Type::NV12)->link(dynamicCalibration->right);
    auto commands = dynamicCalibration->inputControl.createInputQueue();
    auto eeprom = device->readCalibration().getEepromData();
    const float flashedX = eeprom.housingExtrinsics.specTranslation.x + 1.f;
    eeprom.housingExtrinsics.specTranslation.x = flashedX;
    eeprom.housingExtrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;  // Without a socket the parser drops the housing block
    eeprom.housingExtrinsics.rotationMatrix = {{1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};
    dai::CalibrationHandler calibration(eeprom);
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-1, -1, 1, 1};
    refinement.coefficients.assign(32, 0.0);
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);

    pipeline.start();
    commands->send(dai::DynamicCalibrationControl::applyCalibration(calibration, true));
    const auto storedX = [&device]() { return device->readCalibration().getEepromData().housingExtrinsics.specTranslation.x; };
    const auto deadline = std::chrono::steady_clock::now() + 20s;
    const auto refined = [&device]() { return device->getCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value(); };
    while((storedX() != Catch::Approx(flashedX) || !refined()) && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(200ms);
    CHECK(storedX() == Catch::Approx(flashedX));
    CHECK(refined());
    CHECK(device->readCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value() == (device->getPlatform() == dai::Platform::RVC4));
    CHECK(pipeline.isRunning());
    pipeline.stop();
    pipeline.wait();
}
#endif
