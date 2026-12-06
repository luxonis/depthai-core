#include "../../helpers/fork_child.hpp"

#include <catch2/catch_all.hpp>

#include "utility/Resources.hpp"

// The library starts threads that a fork() child does not get: Resources unpacks the firmware on them, and the
// ThreadedNode logger writes from one.

using dai::test::exitedCleanly;
using dai::test::runInForkedChild;

TEST_CASE("a fork child gets the firmware while the parent is still unpacking it") {
    // The unpack takes hundreds of milliseconds, so this forks while it runs.
    dai::Resources::getInstance();
    const int status = runInForkedChild([] {
        (void)dai::Resources::getInstance().getDeviceFirmware(false);
        (void)dai::Resources::getInstance().getBootloaderFirmware();
    });
    REQUIRE(exitedCleanly(status));
}

TEST_CASE("a fork child exits through exit() without waiting for the parent's threads") {
    (void)dai::Resources::getInstance().getDeviceFirmware(false);
    const int status = runInForkedChild([] {});
    REQUIRE(exitedCleanly(status));
}
