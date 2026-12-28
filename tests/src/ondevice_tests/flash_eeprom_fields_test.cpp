#include <array>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <depthai/depthai.hpp>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

// Nodes
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/device/EepromError.hpp"

class EepromRestoreGuard {
   public:
    explicit EepromRestoreGuard(std::shared_ptr<dai::Device> dev)
        : device(std::move(dev)), deviceId(device->getDeviceId()), originalCalibration(device->readCalibration()) {
        REQUIRE_FALSE(deviceId.empty());
    }

    ~EepromRestoreGuard() {
        try {
            restore();
        } catch(const std::exception& e) {
            std::cerr << "[EEPROM RESTORE FAILED] " << e.what() << std::endl;
        }
    }

    void restore() {
        if(restored) return;
        if(device->isClosed()) {
            dai::Device reopened{dai::DeviceInfo(deviceId)};
            reopened.flashCalibration(originalCalibration);
        } else {
            device->flashCalibration(originalCalibration);
        }
        restored = true;
    }

   private:
    std::shared_ptr<dai::Device> device;
    std::string deviceId;
    dai::CalibrationHandler originalCalibration;
    bool restored = false;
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

    REQUIRE_NOTHROW(restore.restore());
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
    REQUIRE_NOTHROW(restore.restore());
}

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
TEST_CASE("DynamicCalibration flashes refinements on RVC4 and applies them at runtime only on RVC2") {
    using namespace std::chrono_literals;
    auto device = std::make_shared<dai::Device>();
    // Constructed before the pipeline so EEPROM restoration runs after pipeline.stop()/wait() and cannot race a late queued flash.
    EepromRestoreGuard restore(device);
    dai::Pipeline pipeline(device);
    auto dynamicCalibration = pipeline.create<dai::node::DynamicCalibration>();
    dynamicCalibration->setRunOnHost(device->getPlatform() != dai::Platform::RVC4);
    const auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    const auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    left->requestFullResolutionOutput(dai::ImgFrame::Type::NV12)->link(dynamicCalibration->left);
    right->requestFullResolutionOutput(dai::ImgFrame::Type::NV12)->link(dynamicCalibration->right);
    auto commands = dynamicCalibration->inputControl.createInputQueue();
    auto eeprom = device->readCalibration().getEepromData();
    const float storedX = eeprom.housingExtrinsics.specTranslation.x;
    eeprom.housingExtrinsics.specTranslation.x = storedX + 1.f;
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
    const auto waitForRefinement = [&device](double coefficient) {
        const auto deadline = std::chrono::steady_clock::now() + 20s;
        do {
            const auto refined = device->getCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
            if(refined && !refined->coefficients.empty() && refined->coefficients.front() == coefficient) return true;
            std::this_thread::sleep_for(200ms);
        } while(std::chrono::steady_clock::now() < deadline);
        return false;
    };
    REQUIRE(waitForRefinement(0.0));
    // Both commands run on the same worker, so the second runtime update confirms the first command has finished.
    refinement.coefficients.front() = 0.001;
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);
    commands->send(dai::DynamicCalibrationControl::applyCalibration(calibration));
    REQUIRE(waitForRefinement(0.001));
    const bool storesRefinements = device->getPlatform() == dai::Platform::RVC4;
    const auto stored = device->readCalibration();
    CHECK(stored.getEepromData().housingExtrinsics.specTranslation.x == Catch::Approx(storesRefinements ? storedX + 1.f : storedX));
    const auto storedRefinement = stored.getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    REQUIRE(storedRefinement.has_value() == storesRefinements);
    if(storesRefinements) CHECK(storedRefinement->coefficients.front() == 0.0);
    CHECK(pipeline.isRunning());
    pipeline.stop();
    pipeline.wait();
    REQUIRE_NOTHROW(restore.restore());
}
#endif

TEST_CASE("RVC4 EEPROM rejects invalid matrices, oversized fields, and invalid version high bits") {
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("RVC4-only EEPROM validation test");
    EepromRestoreGuard restore(device);

    const dai::EepromData original = device->readCalibration().getEepromData();

    // Non-3x3 matrix must be rejected instead of reading out of bounds, naming the offending field.
    {
        dai::EepromData badRows = original;
        badRows.housingExtrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;
        badRows.housingExtrinsics.rotationMatrix = {{1.f, 0.f}};
        REQUIRE_THROWS_WITH(device->flashCalibration(dai::CalibrationHandler(badRows)), Catch::Matchers::ContainsSubstring("housingExtrinsics.rotationMatrix"));

        dai::EepromData badCols = original;
        badCols.housingExtrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;
        badCols.housingExtrinsics.rotationMatrix = {{1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f}};
        REQUIRE_THROWS_WITH(device->flashCalibration(dai::CalibrationHandler(badCols)), Catch::Matchers::ContainsSubstring("housingExtrinsics.rotationMatrix"));
    }

    // Arbitrary upper-16-bit values (including bit-subsets of 0x55AA0000) and out-of-range versions must be rejected.
    for(const uint32_t badVersion : {0u, 99u, 0x10000007u, 0x55000007u}) {
        CAPTURE(badVersion);
        dai::EepromData bad = original;
        bad.distortionRefinements.clear();
        bad.version = badVersion;
        REQUIRE_THROWS_WITH(device->flashCalibration(dai::CalibrationHandler(bad)), Catch::Matchers::ContainsSubstring("version"));
    }

    // Exact-capacity non-protected string (7 chars in char[8]) succeeds; 8 chars must be rejected.
    {
        dai::EepromData exactCustom = original;
        exactCustom.boardCustom = "1234567";
        REQUIRE_NOTHROW(device->flashCalibration(dai::CalibrationHandler(exactCustom)));
        CHECK(device->readCalibration().getEepromData().boardCustom == "1234567");

        dai::EepromData tooLongCustom = original;
        tooLongCustom.boardCustom = "12345678";
        REQUIRE_THROWS_AS(device->flashCalibration(dai::CalibrationHandler(tooLongCustom)), dai::EepromError);
    }

    // Oversized distortion coefficients (> 14) must be rejected.
    if(!original.cameraData.empty()) {
        dai::EepromData badDistortion = original;
        badDistortion.cameraData.begin()->second.distortionCoeff.assign(15, 0.0f);
        REQUIRE_THROWS_AS(device->flashCalibration(dai::CalibrationHandler(badDistortion)), dai::EepromError);
    }

    // More than MAX_CAMERAS (8) camera entries must be rejected.
    {
        dai::EepromData tooManyCameras = original;
        const std::array<dai::CameraBoardSocket, 9> sockets = {dai::CameraBoardSocket::CAM_A,
                                                               dai::CameraBoardSocket::CAM_B,
                                                               dai::CameraBoardSocket::CAM_C,
                                                               dai::CameraBoardSocket::CAM_D,
                                                               dai::CameraBoardSocket::CAM_E,
                                                               dai::CameraBoardSocket::CAM_F,
                                                               dai::CameraBoardSocket::CAM_G,
                                                               dai::CameraBoardSocket::CAM_H,
                                                               dai::CameraBoardSocket::CAM_I};
        for(const auto socket : sockets) {
            tooManyCameras.cameraData.emplace(socket, dai::CameraInfo{});
        }
        REQUIRE_THROWS_AS(device->flashCalibration(dai::CalibrationHandler(tooManyCameras)), dai::EepromError);
    }

    // Rejected flashes must leave the last valid EEPROM data intact.
    CHECK(device->readCalibration().getEepromData().boardCustom == "1234567");
    REQUIRE_NOTHROW(restore.restore());
}

TEST_CASE("RVC4 EEPROM protected-field roundtrip for 16/24-char deviceName, 25-char rejection, and V3 calibration") {
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("RVC4-only EEPROM test");
    const char* allowEnv = std::getenv("DEPTHAI_ALLOW_FACTORY_FLASHING");
    const std::string allowStr = allowEnv != nullptr ? allowEnv : "";
    if(allowStr != "235539980" && allowStr != "868632271") {
        SKIP("Requires protected EEPROM flashing permissions (DEPTHAI_ALLOW_FACTORY_FLASHING=235539980)");
    }

    EepromRestoreGuard restore(device);
    const dai::EepromData original = device->readCalibration().getEepromData();

    // 16-char and 24-char deviceName span batch_name (15 chars) + batch2_name (9 chars); 25 chars must fail.
    for(const std::string name : {"0123456789abcdef", "0123456789abcdef01234567"}) {
        CAPTURE(name);
        dai::EepromData updated = original;
        updated.deviceName = name;
        REQUIRE_NOTHROW(device->flashCalibration(dai::CalibrationHandler(updated)));
        CHECK(device->readCalibration().getEepromData().deviceName == name);
    }
    {
        dai::EepromData tooLong = original;
        tooLong.deviceName = "0123456789abcdef012345678";
        REQUIRE_THROWS_AS(device->flashCalibration(dai::CalibrationHandler(tooLong)), dai::EepromError);
    }

    // V3 calibration store + load must preserve V3 fields (boardName, boardRev, FOV, rectifiedRotationLeft, baselines).
    {
        dai::EepromData v3{};
        v3.version = 3;
        v3.boardName = "OAK-V3-TEST";
        v3.boardRev = "R1V3";
        v3.cameraData[dai::CameraBoardSocket::CAM_A].specHfovDeg = 69.5f;
        v3.cameraData[dai::CameraBoardSocket::CAM_B].specHfovDeg = 71.25f;
        v3.cameraData[dai::CameraBoardSocket::CAM_B].extrinsics.specTranslation = {7.5f, 0.f, 0.f};
        v3.cameraData[dai::CameraBoardSocket::CAM_C].extrinsics.specTranslation = {3.75f, 0.f, 0.f};
        v3.stereoRectificationData.rectifiedRotationLeft = {{1.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, {0.f, 0.f, 1.f}};

        REQUIRE_NOTHROW(device->flashCalibration(dai::CalibrationHandler(v3)));
        const dai::EepromData loaded = device->readCalibration().getEepromData();
        CHECK(loaded.version == 3);
        CHECK(loaded.boardName == "OAK-V3-TEST");
        CHECK(loaded.boardRev == "R1V3");
        REQUIRE(loaded.cameraData.count(dai::CameraBoardSocket::CAM_A) == 1);
        REQUIRE(loaded.cameraData.count(dai::CameraBoardSocket::CAM_B) == 1);
        REQUIRE(loaded.cameraData.count(dai::CameraBoardSocket::CAM_C) == 1);
        CHECK(loaded.cameraData.at(dai::CameraBoardSocket::CAM_A).specHfovDeg == Catch::Approx(69.5f));
        CHECK(loaded.cameraData.at(dai::CameraBoardSocket::CAM_B).specHfovDeg == Catch::Approx(71.25f));
        CHECK(loaded.cameraData.at(dai::CameraBoardSocket::CAM_C).specHfovDeg == Catch::Approx(71.25f));
        CHECK(loaded.cameraData.at(dai::CameraBoardSocket::CAM_C).extrinsics.specTranslation.x == Catch::Approx(-7.5f));
        CHECK(loaded.cameraData.at(dai::CameraBoardSocket::CAM_B).extrinsics.specTranslation.x == Catch::Approx(3.75f));
        REQUIRE(loaded.stereoRectificationData.rectifiedRotationLeft.size() == 3);
        for(size_t r = 0; r < 3; ++r) {
            REQUIRE(loaded.stereoRectificationData.rectifiedRotationLeft[r].size() == 3);
            for(size_t c = 0; c < 3; ++c) {
                CHECK(loaded.stereoRectificationData.rectifiedRotationLeft[r][c] == Catch::Approx(r == c ? 1.f : 0.f));
            }
        }
    }

    REQUIRE_NOTHROW(restore.restore());
}
