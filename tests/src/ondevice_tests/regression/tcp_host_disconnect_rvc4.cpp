#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
using dai::test::runOwnerUntilAbruptExitIn;

TEST_CASE("RVC4 TCP device opens by name right after abrupt host exit") {
    // For a few seconds after its host dies the gate still reports the old session (GATE_BOOTED). dai::Device must wait
    // for it within the default search time (ctest sets DEPTHAI_SEARCH_TIMEOUT to the default for this test): a
    // connection made at once was refused with "Device is already used by another application/process". The case
    // proves the wait only when the discovery lands in that window: a sample right after the exit must see it, else
    // the setup is repeated and a last miss fails the case.
    const auto owner = runOwnerUntilAbruptExitIn(X_LINK_RVC4, X_LINK_GATE_BOOTED);
    const auto id = owner.device.getDeviceId();
    CAPTURE(id, XLinkDeviceStateToStr(owner.state));
    REQUIRE(owner.state == X_LINK_GATE_BOOTED);  // The gate still reports the old session: the reopen starts in the window

    dai::Device reopened{dai::DeviceInfo(owner.device.name)};
    const auto seconds = std::chrono::duration<double>(Clock::now() - owner.exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 30.0);
}
