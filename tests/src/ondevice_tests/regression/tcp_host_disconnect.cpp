#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
using dai::test::runOwnerUntilAbruptExitIn;

TEST_CASE("RVC2 TCP device opens by name right after abrupt host exit") {
    // For a moment after its host dies the device still answers discovery as booted, then it reboots and is back as a
    // bootloader 11 to 22 s later, depending on the board. dai::Device must wait for it: a connection made at once
    // reached the bootloader's XLink port mid-reboot and failed after about 50 s with "Device already closed or
    // disconnected". The wait is the default search time plus the boot timeout (10 s + 15 s; ctest sets
    // DEPTHAI_SEARCH_TIMEOUT to the default for this test), so it needs no configuration.
    // The case proves the wait only when the discovery lands in the booted window, which lasts under a second: a
    // sample right after the exit must see it, else the setup is repeated and a last miss fails the case instead of
    // passing it. A discovery of a device that answers returns at once.
    const auto owner = runOwnerUntilAbruptExitIn(X_LINK_MYRIAD_X, X_LINK_BOOTED);
    const auto id = owner.device.getDeviceId();
    CAPTURE(id, XLinkDeviceStateToStr(owner.state));
    REQUIRE(owner.state == X_LINK_BOOTED);  // Still held by the dead host: the reopen starts in the window

    dai::Device reopened{dai::DeviceInfo(owner.device.name)};
    const auto seconds = std::chrono::duration<double>(Clock::now() - owner.exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 40.0);  // Found within 25 s, then the firmware boots
}
