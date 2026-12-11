#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <stdexcept>
#include <thread>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
using dai::test::discoverState;
using dai::test::runOwnerUntilAbruptExit;
using dai::test::waitForIdleTcpDevice;

TEST_CASE("RVC2 TCP device recovers after abrupt host exit") {
    const auto selected = waitForIdleTcpDevice(X_LINK_MYRIAD_X);
    REQUIRE(selected.has_value());
    const auto id = selected->getDeviceId();
    CAPTURE(id);

    const int status = runOwnerUntilAbruptExit(selected->name);
    if(status == -1) FAIL("Device owner did not exit within 60 seconds");
    REQUIRE(status == 0);

    // System logs used to keep the watchdog alive for ~64 seconds after host exit.
    const auto exited = Clock::now();
    const auto deadline = exited + std::chrono::seconds(30);
    bool recovered = false;
    dai::DeviceInfo recoveredInfo;
    while(Clock::now() < deadline) {
        try {
            for(const auto& info : dai::Device::getAllConnectedDevices()) {
                if(info.getDeviceId() == id && info.state == X_LINK_BOOTLOADER) {
                    recoveredInfo = info;
                    recovered = true;
                    break;
                }
            }
        } catch(const std::runtime_error&) {
            // Explicit-IP discovery can fail while the device resets.
        }
        if(recovered) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    const auto seconds = std::chrono::duration<double>(Clock::now() - exited).count();
    CAPTURE(seconds);
    REQUIRE(recovered);
    REQUIRE(seconds < 30.0);
    dai::Device reopened(recoveredInfo);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
}

TEST_CASE("RVC2 TCP device opens by name right after abrupt host exit") {
    // For a moment after its host dies the device still answers discovery as booted, then it reboots and is back as a
    // bootloader 11 to 22 s later, depending on the board. dai::Device must wait for it: a connection made at once
    // reached the bootloader's XLink port mid-reboot and failed after about 50 s with "Device already closed or
    // disconnected". The wait is the default search time plus the boot timeout (10 s + 15 s; ctest sets
    // DEPTHAI_SEARCH_TIMEOUT to the default for this test), so it needs no configuration.
    // The case proves the wait only when the discovery lands in the booted window, which lasts under a second: the
    // sample below makes a miss a failure instead of a pass. A discovery of a device that answers returns at once.
    const auto selected = waitForIdleTcpDevice(X_LINK_MYRIAD_X);
    REQUIRE(selected.has_value());
    const auto id = selected->getDeviceId();
    CAPTURE(id);

    const int status = runOwnerUntilAbruptExit(selected->name);
    if(status == -1) FAIL("Device owner did not exit within 60 seconds");
    REQUIRE(status == 0);

    const auto exited = Clock::now();
    const auto stateAfterExit = discoverState(selected->name);
    CAPTURE(XLinkDeviceStateToStr(stateAfterExit));
    REQUIRE(stateAfterExit == X_LINK_BOOTED);  // Still held by the dead host: the reopen starts in the window
    dai::Device reopened{dai::DeviceInfo(selected->name)};
    const auto seconds = std::chrono::duration<double>(Clock::now() - exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 40.0);  // Found within 25 s, then the firmware boots
}
