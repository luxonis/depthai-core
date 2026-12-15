// Distortion refinements cross the host/firmware wire format intact. Only the device's runtime calibration changes:
// nothing is written to its EEPROM.
#include <catch2/catch_all.hpp>

#include "depthai/device/Device.hpp"
#include "depthai/device/EepromError.hpp"

TEST_CASE("A distortion refinement reaches the device's runtime calibration and comes back unchanged") {
    dai::Device device;
    auto calibration = device.readCalibration();  // Also proves that calibration without refinements still reads
    dai::DistortionRefinement refinement;
    refinement.nx = refinement.ny = 4;
    refinement.gridBounds = {-0.8, -0.6, 0.8, 0.6};
    for(int i = 0; i < 32; ++i) refinement.controlPoints.push_back(0.001 * i);
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);
    CHECK_THROWS_AS(device.flashCalibration(calibration), dai::EepromError);  // Refused on the host, before anything is written

    device.setCalibration(calibration);
    const auto back = device.getCalibration().getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    REQUIRE(back.has_value());
    CHECK(back->nx == 4);
    CHECK(back->gridBounds == refinement.gridBounds);
    CHECK(back->controlPoints == refinement.controlPoints);
}
