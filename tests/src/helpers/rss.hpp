#pragma once

#include <catch2/catch_all.hpp>
#include <fstream>
#include <string>

namespace dai::test {

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
inline constexpr bool sanitized = true;
#elif defined(__has_feature)
    #if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
inline constexpr bool sanitized = true;
    #else
inline constexpr bool sanitized = false;
    #endif
#else
inline constexpr bool sanitized = false;
#endif

inline long rssAnonMiB() {
    std::ifstream status("/proc/self/status");
    for(std::string line; std::getline(status, line);) {
        if(line.rfind("RssAnon:", 0) == 0) return std::stol(line.substr(8)) / 1024;
    }
    FAIL("no RssAnon in /proc/self/status");
    return 0;
}

}  // namespace dai::test
