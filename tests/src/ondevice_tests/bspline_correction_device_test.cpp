// B-spline corrections cross the host/firmware wire format intact. Only the device's runtime calibration changes:
// nothing is written to its EEPROM.
#include <catch2/catch_all.hpp>

#include "depthai/device/Device.hpp"
#include "depthai/device/EepromError.hpp"

TEST_CASE("A B-spline correction reaches the device's runtime calibration and comes back unchanged") {
    dai::Device device;
    auto calibration = device.readCalibration();  // Also proves that calibration without corrections still reads
    dai::BsplineCorrection correction;
    correction.nx = correction.ny = 4;
    correction.gridBounds = {-0.8, -0.6, 0.8, 0.6};
    for(int i = 0; i < 32; ++i) correction.controlPoints.push_back(0.001 * i);
    calibration.setBsplineCorrection(dai::CameraBoardSocket::CAM_B, correction);
    CHECK_THROWS_AS(device.flashCalibration(calibration), dai::EepromError);  // Refused on the host, before anything is written

    device.setCalibration(calibration);
    const auto back = device.getCalibration().getBsplineCorrection(dai::CameraBoardSocket::CAM_B);
    REQUIRE(back.has_value());
    CHECK(back->nx == 4);
    CHECK(back->gridBounds == correction.gridBounds);
    CHECK(back->controlPoints == correction.controlPoints);
}
