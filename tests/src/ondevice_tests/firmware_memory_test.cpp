#include <catch2/catch_all.hpp>
#include <fstream>
#include <string>

#include "depthai/depthai.hpp"

static long rssAnonMiB() {
    std::ifstream status("/proc/self/status");
    for(std::string line; std::getline(status, line);) {
        if(line.rfind("RssAnon:", 0) == 0) return std::stol(line.substr(8)) / 1024;
    }
    FAIL("no RssAnon in /proc/self/status");
    return 0;
}

TEST_CASE("an open device does not keep the firmware it booted from") {
    dai::initialize();
    const long before = rssAnonMiB();
    dai::Device device;
    INFO(device.getDeviceName() << ": RssAnon " << before << " MiB before, " << rssAnonMiB() << " MiB with the device open");
    REQUIRE(rssAnonMiB() - before < 20);  // the RVC2 firmware alone is 40 MiB
}
