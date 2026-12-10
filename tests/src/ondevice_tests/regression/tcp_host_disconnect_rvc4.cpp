#include <catch2/catch_test_macros.hpp>
#include <chrono>

#include "depthai/depthai.hpp"
#include "tcp_host_disconnect_common.hpp"

using dai::test::Clock;
using dai::test::runOwnerUntilAbruptExit;
using dai::test::waitForIdleTcpDevice;

TEST_CASE("RVC4 TCP device opens by name right after abrupt host exit") {
    // For a few seconds after its host dies the gate still reports the old session (GATE_BOOTED). dai::Device must wait
    // for it within DEPTHAI_SEARCH_TIMEOUT (30 s under ctest): a connection made at once was refused with "Device is
    // already used by another application/process". The case exercises that path only when the first discovery lands
    // in that window; the child's exit is seen within 50 ms, so it does.
    const auto selected = waitForIdleTcpDevice(X_LINK_RVC4);
    REQUIRE(selected.has_value());
    const auto id = selected->getDeviceId();
    CAPTURE(id);

    const int status = runOwnerUntilAbruptExit(selected->name);
    if(status == -1) FAIL("Device owner did not exit within 60 seconds");
    REQUIRE(status == 0);

    const auto exited = Clock::now();
    dai::Device reopened{dai::DeviceInfo(selected->name)};  // At once, while the gate still reports the old session
    const auto seconds = std::chrono::duration<double>(Clock::now() - exited).count();
    CAPTURE(seconds);
    REQUIRE(reopened.getDeviceInfo().getDeviceId() == id);
    REQUIRE(seconds < 30.0);
}
