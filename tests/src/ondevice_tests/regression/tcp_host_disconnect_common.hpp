#pragma once

#include <XLink/XLink.h>

#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "subprocess.hpp"

#ifndef DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH
    #error "Define DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH for this target, as tests/CMakeLists.txt does for tcp_host_disconnect_test"
#endif

namespace dai::test {

using Clock = std::chrono::steady_clock;

// The previous test can close the device just before the next one starts. An RVC2 device then reboots and is not
// discoverable for some seconds, and an RVC4 gate still reports the old session: wait for it, as dai::Device does
// (DEPTHAI_SEARCH_TIMEOUT).
inline std::optional<dai::DeviceInfo> waitForIdleTcpDevice(XLinkPlatform_t platform) {
    std::optional<dai::DeviceInfo> selected;
    const auto searchDeadline = Clock::now() + std::chrono::seconds(30);
    while(true) {
        try {
            const auto devices = dai::Device::getAllAvailableDevices();
            const auto found = std::find_if(devices.begin(), devices.end(), [platform](const dai::DeviceInfo& info) {
                return info.protocol == X_LINK_TCP_IP && info.platform == platform && info.state != X_LINK_GATE_BOOTED;
            });
            if(found != devices.end()) selected = *found;
        } catch(const std::runtime_error&) {
            // Explicit-IP discovery can fail while the device resets.
        }
        if(selected || Clock::now() >= searchDeadline) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    return selected;
}

inline XLinkDeviceState_t discoverState(const std::string& deviceName) {
    deviceDesc_t desc = {};
    if(dai::XLinkConnection::findFirstSuitableDevice(dai::DeviceInfo(deviceName), desc) != X_LINK_SUCCESS) return X_LINK_ANY_STATE;
    return desc.state;
}

inline int runOwnerUntilAbruptExit(const std::string& deviceName) {
    subprocess::Popen child(std::vector<std::string>{DEPTHAI_TCP_DISCONNECT_TEST_CHILD_PATH, deviceName});
    const auto startupDeadline = Clock::now() + std::chrono::seconds(60);
    int status = child.poll();
    while(status == -1 && Clock::now() < startupDeadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        status = child.poll();
    }
    if(status == -1) {
        child.kill();
        child.wait();
    }
    return status;
}

struct AbruptExit {
    dai::DeviceInfo device;
    Clock::time_point exited;
    XLinkDeviceState_t state = X_LINK_ANY_STATE;
};

// Runs the owner child until its abrupt exit and samples the device at once. A sample that misses `stateAfterExit`
// means this process was stalled past the window, not that the device misbehaved: the setup is repeated, up to
// `attempts` times. The caller still asserts the state, so an accepted attempt proves the window was hit.
inline AbruptExit runOwnerUntilAbruptExitIn(XLinkPlatform_t platform, XLinkDeviceState_t stateAfterExit, int attempts = 3) {
    AbruptExit result;
    for(int attempt = 1; attempt <= attempts; attempt++) {
        const auto selected = waitForIdleTcpDevice(platform);
        REQUIRE(selected.has_value());
        const int status = runOwnerUntilAbruptExit(selected->name);
        if(status == -1) FAIL("Device owner did not exit within 60 seconds");
        REQUIRE(status == 0);
        result.exited = Clock::now();
        result.state = discoverState(selected->name);
        result.device = *selected;
        if(result.state == stateAfterExit) break;
        WARN("Attempt " << attempt << ": the device answered as " << XLinkDeviceStateToStr(result.state) << " right after the owner exit, not "
                        << XLinkDeviceStateToStr(stateAfterExit) << ": this process was stalled past the window, repeating the setup");
    }
    return result;
}

}  // namespace dai::test
