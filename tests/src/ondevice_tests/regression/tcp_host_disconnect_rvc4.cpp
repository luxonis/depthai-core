#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
using dai::test::discoverState;
using dai::test::runOwnerUntilAbruptExit;
using dai::test::waitForIdleTcpDevice;

TEST_CASE("RVC4 TCP device opens by name right after abrupt host exit") {
    // For a few seconds after its host dies the gate still reports the old session (GATE_BOOTED). dai::Device must wait
    // for it within the default search time (ctest sets DEPTHAI_SEARCH_TIMEOUT to the default for this test): a
    // connection made at once was refused with "Device is already used by another application/process". The case
    // proves the wait only when the discovery lands in that window: the sample below makes a miss a failure.
    const auto selected = waitForIdleTcpDevice(X_LINK_RVC4);
    REQUIRE(selected.has_value());
    const auto id = selected->getDeviceId();
    CAPTURE(id);

    const int status = runOwnerUntilAbruptExit(selected->name);
    if(status == -1) FAIL("Device owner did not exit within 60 seconds");
    REQUIRE(status == 0);

    const auto exited = Clock::now();
    const auto stateAfterExit = discoverState(selected->name);
    CAPTURE(XLinkDeviceStateToStr(stateAfterExit));
    REQUIRE(stateAfterExit == X_LINK_GATE_BOOTED);  // The gate still reports the old session: the reopen starts in the window
    dai::Device reopened{dai::DeviceInfo(selected->name)};
    const auto seconds = std::chrono::duration<double>(Clock::now() - exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 30.0);
}
