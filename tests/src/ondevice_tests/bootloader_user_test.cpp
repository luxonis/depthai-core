#include <catch2/catch_all.hpp>
#include <chrono>
#include <thread>

#include "depthai/device/DeviceBase.hpp"
#include "depthai/device/DeviceBootloader.hpp"
#include "depthai/xlink/XLinkConnection.hpp"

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

TEST_CASE("getFlashedVersion keeps the flashed bootloader version after the embedded bootloader is booted") {
    auto [found, info] = dai::DeviceBase::getAnyAvailableDevice(std::chrono::seconds(30));
    REQUIRE(found);
    if(info.state == X_LINK_UNBOOTED) {
        dai::DeviceBootloader bootloader(info);
        REQUIRE_FALSE(bootloader.getFlashedVersion().has_value());
        return;
    }

    std::string flashed;
    {
        dai::DeviceBootloader bootloader(info);
        REQUIRE_FALSE(bootloader.isEmbeddedVersion());
        flashed = bootloader.getFlashedVersion().value().toString();
        REQUIRE(flashed == bootloader.getVersion().toString());
    }

    const auto deviceId = info.getDeviceId();
    const auto state = info.state;  // The device reboots on close and is briefly listed as UNBOOTED, with no flashed version to read
    for(int retry = 0; retry < 30; ++retry) {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        std::tie(found, info) = dai::XLinkConnection::getDeviceById(deviceId, state);
        if(found) break;
    }
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info, true);
    REQUIRE(bootloader.isEmbeddedVersion());
    REQUIRE(bootloader.getFlashedVersion().value().toString() == flashed);
    const bool supported = bootloader.getType() == dai::DeviceBootloader::Type::NETWORK && dai::Version(flashed) >= dai::Version("0.0.21");
    REQUIRE(bootloader.isUserBootloaderSupported() == supported);
}
