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
