#pragma once

#include <chrono>

#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    #include <ctime>
#endif

namespace dai {
namespace utility {

inline std::chrono::steady_clock::time_point deviceNow() {
    using namespace std::chrono;
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    timespec now{};
    clock_gettime(CLOCK_MONOTONIC_RAW, &now);
    return steady_clock::time_point(duration_cast<steady_clock::duration>(seconds(now.tv_sec) + nanoseconds(now.tv_nsec)));
#else
    return steady_clock::now();
#endif
}

}  // namespace utility
}  // namespace dai
