// B-spline corrections cross the host/firmware wire format intact. Only the device's runtime calibration changes:
// nothing is written to its EEPROM.
#include <catch2/catch_all.hpp>

#include "depthai/device/Device.hpp"
#include "depthai/device/EepromError.hpp"

namespace {
dai::BsplineCorrection smallCorrection() {
    dai::BsplineCorrection correction;
    correction.nx = correction.ny = 4;
    correction.gridBounds = {-0.8, -0.6, 0.8, 0.6};
    for(int i = 0; i < 32; ++i) correction.controlPoints.push_back(0.001 * i);
    return correction;
}
}  // namespace

TEST_CASE("A B-spline correction reaches the device's runtime calibration and comes back unchanged") {
    dai::Device device;
    auto calibration = device.readCalibration();  // Also proves that calibration without corrections still reads
    const auto correction = smallCorrection();
    calibration.setBsplineCorrection(dai::CameraBoardSocket::CAM_B, correction);

    device.setCalibration(calibration);
    const auto back = device.getCalibration().getBsplineCorrection(dai::CameraBoardSocket::CAM_B);
    REQUIRE(back.has_value());
    CHECK(back->nx == 4);
    CHECK(back->gridBounds == correction.gridBounds);
    CHECK(back->controlPoints == correction.controlPoints);
}

TEST_CASE("flashCalibration refuses B-spline corrections on a device that cannot store them") {
    dai::Device device;
    if(device.getPlatform() == dai::Platform::RVC4) SKIP("RVC4 stores corrections next to its EEPROM");
    auto calibration = device.readCalibration();
    calibration.setBsplineCorrection(dai::CameraBoardSocket::CAM_B, smallCorrection());
    CHECK_THROWS_AS(device.flashCalibration(calibration), dai::EepromError);  // Thrown before anything is sent to the EEPROM
}
