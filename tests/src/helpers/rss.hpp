#pragma once

#include <catch2/catch_all.hpp>
#include <fstream>
#include <string>

namespace dai::test {

inline long rssAnonMiB() {
    std::ifstream status("/proc/self/status");
    for(std::string line; std::getline(status, line);) {
        if(line.rfind("RssAnon:", 0) == 0) return std::stol(line.substr(8)) / 1024;
    }
    FAIL("no RssAnon in /proc/self/status");
    return 0;
}

}  // namespace dai::test
