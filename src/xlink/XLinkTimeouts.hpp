#pragma once

#include <chrono>

namespace dai::xlink {

constexpr std::chrono::milliseconds DEFAULT_BOOTUP_TIMEOUT{15000};

std::chrono::milliseconds getBootupTimeout();

}  // namespace dai::xlink
