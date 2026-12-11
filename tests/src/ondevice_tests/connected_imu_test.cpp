#include <catch2/catch_all.hpp>

#include "depthai/depthai.hpp"

TEST_CASE("getConnectedIMU reports a device without an IMU as an empty string") {
    dai::Device device;
    INFO("device " << device.getDeviceName() << " IMU '" << device.getConnectedIMU() << "'");
    REQUIRE(device.getConnectedIMU() != "NONE");

    device.overrideCameraFeatures(device.getConnectedCameraFeatures(), "NONE");  // the firmware then reports no IMU, as on a device without one
    REQUIRE(device.getConnectedIMU().empty());
}
