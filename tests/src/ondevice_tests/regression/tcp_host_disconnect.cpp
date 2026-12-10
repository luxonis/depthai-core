#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <stdexcept>
#include <thread>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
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
    // For a moment after its host dies the device still answers discovery as booted, then it reboots. dai::Device must
    // wait for it within DEPTHAI_SEARCH_TIMEOUT (30 s under ctest): a connection made at once reached the bootloader's
    // XLink port mid-reboot and failed after about 50 s with "Device already closed or disconnected".
    // The case exercises that path only when the first discovery lands in the booted window, which lasts under a
    // second. The child's exit is seen within 50 ms, so it does; do not sample the state here first, one lookup of a
    // device that does not answer takes 500 ms and would use the window up.
    const auto selected = waitForIdleTcpDevice(X_LINK_MYRIAD_X);
    REQUIRE(selected.has_value());
    const auto id = selected->getDeviceId();
    CAPTURE(id);

    const int status = runOwnerUntilAbruptExit(selected->name);
    if(status == -1) FAIL("Device owner did not exit within 60 seconds");
    REQUIRE(status == 0);

    const auto exited = Clock::now();
    dai::Device reopened{dai::DeviceInfo(selected->name)};  // At once, while the device still answers as booted
    const auto seconds = std::chrono::duration<double>(Clock::now() - exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 30.0);
}
