#include <catch2/catch_all.hpp>

#include "depthai/device/DeviceBootloader.hpp"

TEST_CASE("isUserBootloader returns false on a USB bootloader") {
    auto [found, info] = dai::DeviceBootloader::getFirstAvailableDevice();
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info);
    if(bootloader.getType() != dai::DeviceBootloader::Type::USB) SKIP("Needs a USB bootloader");

    bool isUser = true;
    REQUIRE_NOTHROW(isUser = bootloader.isUserBootloader());
    REQUIRE_FALSE(isUser);
}
