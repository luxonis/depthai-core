#include <catch2/catch_all.hpp>
#include <cstdlib>
#ifdef __GLIBC__
    #include <malloc.h>
#endif

#include "../../helpers/rss.hpp"
#include "depthai/depthai.hpp"
#include "utility/Resources.hpp"

using dai::test::rssAnonMiB;

namespace {
void trimHeap() {
#ifdef __GLIBC__
    malloc_trim(0);
#endif
}
}  // namespace

TEST_CASE("the embedded firmware is not kept in memory after use") {
    if(dai::test::sanitized) SKIP("The sanitizer allocator keeps freed buffers in RSS");
    dai::initialize();
    trimHeap();
    const long before = rssAnonMiB();
    REQUIRE(!dai::Resources::getInstance().getDeviceFirmware(false).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::USB).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::NETWORK).empty());
    trimHeap();
    const long after = rssAnonMiB();
    INFO("RssAnon " << before << " MiB before, " << after << " MiB after");
    REQUIRE(after - before < 20);  // the RVC2 firmware alone is 40 MiB
}

TEST_CASE("the patched OpenVINO firmware differs from the universal one") {
    if(std::getenv("DEPTHAI_DEVICE_BINARY")) SKIP("DEPTHAI_DEVICE_BINARY replaces the embedded firmware");
    const auto universal = dai::Resources::getInstance().getDeviceFirmware(false);
    const auto patched = dai::Resources::getInstance().getDeviceFirmware(false, dai::OpenVINO::VERSION_2021_3);
    REQUIRE(!patched.empty());
    const bool same = patched == universal;  // REQUIRE on the vectors would print 40 MiB of bytes on failure
    REQUIRE_FALSE(same);
}
