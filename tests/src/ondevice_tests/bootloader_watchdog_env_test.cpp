#include <catch2/catch_all.hpp>
#include <chrono>
#include <thread>

#include "depthai/device/DeviceBase.hpp"
#include "depthai/device/DeviceBootloader.hpp"
#include "utility/Environment.hpp"

TEST_CASE("A DEPTHAI_WATCHDOG below the bootloader minimum does not close the connection") {
    dai::utility::setEnv("DEPTHAI_WATCHDOG", "300");                                        // Shorter than the 750 ms ping interval
    auto [found, info] = dai::DeviceBase::getAnyAvailableDevice(std::chrono::seconds(30));  // Waits for a device the previous test is still rebooting
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info);
    dai::utility::unsetEnv("DEPTHAI_WATCHDOG");
    std::this_thread::sleep_for(std::chrono::seconds(5));
    CHECK_FALSE(bootloader.isClosed());
    REQUIRE_NOTHROW(bootloader.getMemoryInfo(dai::DeviceBootloader::Memory::FLASH));
}

TEST_CASE("With DEPTHAI_WATCHDOG=0, isClosed() reports a link the device dropped") {
    dai::utility::setEnv("DEPTHAI_WATCHDOG", "0");  // No monitor thread: only the failed ping can report the drop
    auto [found, info] = dai::DeviceBase::getAnyAvailableDevice(std::chrono::seconds(30));
    REQUIRE(found);
    dai::DeviceBootloader bootloader(info);
    dai::utility::unsetEnv("DEPTHAI_WATCHDOG");
    REQUIRE_FALSE(bootloader.isClosed());
    bootloader.bootUsbRomBootloader();  // The device reboots into its ROM and drops the link; nothing is written to flash
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(!bootloader.isClosed() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(bootloader.isClosed());
}
