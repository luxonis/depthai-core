#include <catch2/catch_all.hpp>
#include <fstream>
#include <string>

#include "depthai/depthai.hpp"
#include "utility/Resources.hpp"

static long rssAnonMiB() {
    std::ifstream status("/proc/self/status");
    for(std::string line; std::getline(status, line);) {
        if(line.rfind("RssAnon:", 0) == 0) return std::stol(line.substr(8)) / 1024;
    }
    FAIL("no RssAnon in /proc/self/status");
    return 0;
}

TEST_CASE("the embedded firmware is not kept in memory after use") {
    const long before = rssAnonMiB();
    dai::initialize();
    REQUIRE(!dai::Resources::getInstance().getDeviceFirmware(false).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::USB).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::NETWORK).empty());
    INFO("RssAnon " << before << " MiB before, " << rssAnonMiB() << " MiB after");
    REQUIRE(rssAnonMiB() - before < 20);  // the RVC2 firmware alone is 40 MiB
}

TEST_CASE("the patched OpenVINO firmware differs from the universal one") {
    const auto universal = dai::Resources::getInstance().getDeviceFirmware(false);
    const auto patched = dai::Resources::getInstance().getDeviceFirmware(false, dai::OpenVINO::VERSION_2021_3);
    REQUIRE(!patched.empty());
    const bool same = patched == universal;
    REQUIRE_FALSE(same);
}
