#include <catch2/catch_all.hpp>
#include <chrono>
#include <thread>

#include "depthai/device/DeviceBase.hpp"
#include "depthai/device/DeviceBootloader.hpp"
#include "utility/Environment.hpp"

TEST_CASE("With DEPTHAI_WATCHDOG=0, isClosed() reports a link the device dropped") {
    dai::utility::setEnv("DEPTHAI_WATCHDOG", "0");  // No monitor thread: only the failed ping can report the drop
    auto [found, info] = dai::DeviceBase::getAnyAvailableDevice(std::chrono::seconds(30));
    REQUIRE(found);
    if(info.protocol != X_LINK_USB_VSC) SKIP("ROM boot takes a PoE device off the network until a power cycle");
    dai::DeviceBootloader bootloader(info);
    dai::utility::unsetEnv("DEPTHAI_WATCHDOG");
    REQUIRE_FALSE(bootloader.isClosed());
    bootloader.bootUsbRomBootloader();  // The device reboots into its ROM and drops the link; nothing is written to flash
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(!bootloader.isClosed() && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK(bootloader.isClosed());
}
