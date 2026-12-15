// Distortion refinements cross the host/firmware wire format intact. Only the device's runtime calibration changes:
// nothing is written to its EEPROM.
#include <catch2/catch_all.hpp>

#include "depthai/device/Device.hpp"
#include "depthai/device/EepromError.hpp"

namespace {
dai::DistortionRefinement smallRefinement() {
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-0.8, -0.6, 0.8, 0.6};
    for(int i = 0; i < 32; ++i) refinement.controlPoints.push_back(0.001 * i);
    return refinement;
}
}  // namespace

TEST_CASE("A distortion refinement reaches the device's runtime calibration and comes back unchanged") {
    dai::Device device;
    auto calibration = device.readCalibration();  // Also proves that calibration without refinements still reads
    const auto refinement = smallRefinement();
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);

    device.setCalibration(calibration);
    const auto back = device.getCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    REQUIRE(back.has_value());
    CHECK(back->nx == 4);
    CHECK(back->gridBounds == refinement.gridBounds);
    CHECK(back->controlPoints == refinement.controlPoints);
}

TEST_CASE("flashCalibration refuses distortion refinements on a device that cannot store them") {
    dai::Device device;
    if(device.getPlatform() == dai::Platform::RVC4) SKIP("RVC4 stores refinements next to its EEPROM");
    auto calibration = device.readCalibration();
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, smallRefinement());
    CHECK_THROWS_AS(device.flashCalibration(calibration), dai::EepromError);  // Thrown before anything is sent to the EEPROM
}
