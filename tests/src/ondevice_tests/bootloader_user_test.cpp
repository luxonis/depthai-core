#include <catch2/catch_all.hpp>
#include <chrono>

#include "depthai/device/DeviceBase.hpp"
#include "depthai/device/DeviceBootloader.hpp"

TEST_CASE("isUserBootloader returns false on a USB bootloader without sending a request") {
    auto [found, info] = dai::DeviceBase::getAnyAvailableDevice(std::chrono::seconds(30));  // Waits for a device the previous test is still rebooting
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info);
    if(bootloader.getType() != dai::DeviceBootloader::Type::USB) SKIP("Needs a USB bootloader");

    bootloader.close();  // Sending the unsupported request now fails, so the check must not send it
    bool isUser = true;
    REQUIRE_NOTHROW(isUser = bootloader.isUserBootloader());
    REQUIRE_FALSE(isUser);
}
