#include <catch2/catch_all.hpp>

#include "depthai/device/DeviceBootloader.hpp"

TEST_CASE("isUserBootloader returns false on a USB bootloader without sending a request") {
    auto [found, info] = dai::DeviceBootloader::getFirstAvailableDevice();
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info);
    if(bootloader.getType() != dai::DeviceBootloader::Type::USB) SKIP("Needs a USB bootloader");

    bootloader.close();  // Sending the unsupported request now fails, so the check must not send it
    bool isUser = true;
    REQUIRE_NOTHROW(isUser = bootloader.isUserBootloader());
    REQUIRE_FALSE(isUser);
}
