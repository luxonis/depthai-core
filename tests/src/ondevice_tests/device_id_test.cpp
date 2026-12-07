#include <catch2/catch_all.hpp>

#include "depthai/device/Device.hpp"

TEST_CASE("getDeviceId is stable and matches DeviceInfo") {
    dai::Device device;
    const auto first = device.getDeviceId();
    REQUIRE_FALSE(first.empty());
    REQUIRE(device.getDeviceId() == first);
    REQUIRE(first == device.getDeviceInfo().getDeviceId());
}
