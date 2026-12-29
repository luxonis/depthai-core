#include <catch2/catch_all.hpp>

#include "../helpers/rss.hpp"
#include "depthai/depthai.hpp"

using dai::test::rssAnonMiB;

TEST_CASE("an open device does not keep the firmware it booted from") {
    if(dai::test::sanitized) SKIP("The sanitizer allocator keeps freed buffers in RSS");
    dai::initialize();
    const long before = rssAnonMiB();
    dai::Device device;
    INFO(device.getDeviceName() << ": RssAnon " << before << " MiB before, " << rssAnonMiB() << " MiB with the device open");
    REQUIRE(rssAnonMiB() - before < 20);  // the RVC2 firmware alone is 40 MiB
}
