#pragma once

#include <chrono>
#include <cmath>

namespace dai {
namespace gate {

/**
 * Approximate send-rate limit of XLinkOut and PeerLinkOut: true when a message has to be skipped to stay below
 * maxFps. The caller counts the messages it sends in messageCounter and updates tPrevMessage on each send.
 */
inline bool skipForFpsLimit(double maxFps,
                            std::chrono::steady_clock::time_point& tPrevMessage,
                            std::chrono::steady_clock::time_point& tPrevSecond,
                            int& messageCounter) {
    using namespace std::chrono;
    if(maxFps <= 0.0) return false;
    const auto now = steady_clock::now();
    // Reset counter every second
    if(now - tPrevSecond > 1s) {
        messageCounter = 0;
        tPrevSecond = now;
    }
    const auto minPeriod = duration<double>(1.0 / (maxFps * 1.05));
    return (now - tPrevMessage) < minPeriod || messageCounter >= std::ceil(maxFps);
}

}  // namespace gate
}  // namespace dai
