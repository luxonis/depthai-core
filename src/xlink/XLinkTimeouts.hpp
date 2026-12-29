#pragma once

#include <chrono>

namespace dai::xlink {

constexpr std::chrono::milliseconds DEFAULT_BOOTUP_TIMEOUT{15000};

std::chrono::milliseconds getBootupTimeout();  // DEPTHAI_BOOTUP_TIMEOUT, or DEFAULT_BOOTUP_TIMEOUT: how long a device gets to boot

}  // namespace dai::xlink
