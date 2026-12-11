#pragma once

// Shared by the host-disconnect regression tests: a child process that opens the device and exits without closing it,
// and the wait for the device to be idle again before a case starts.

#include <XLink/XLink.h>

#include <algorithm>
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
            const auto devices = dai::Device::getAllAvailableDevices();  // Leaves out booted devices, not gate sessions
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

// One discovery of the device by name. Returns its state, or X_LINK_ANY_STATE when it does not answer. A device that
// answers is found at once; one that does not takes the 500 ms discovery timeout.
inline XLinkDeviceState_t discoverState(const std::string& deviceName) {
    deviceDesc_t desc = {};
    if(dai::XLinkConnection::findFirstSuitableDevice(dai::DeviceInfo(deviceName), desc) != X_LINK_SUCCESS) return X_LINK_ANY_STATE;
    return desc.state;
}

// Opens the device in a child process that exits without running the Device destructor, as a killed host does.
// Returns the child's exit status, or -1 when it did not exit within 60 seconds.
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

}  // namespace dai::test
