#include <catch2/catch_all.hpp>

#include "XLink/XLinkLog.h"
#include "depthai/utility/Initialization.hpp"

// ctest runs this with XLINK_LEVEL=DEBUG (upper case), see tests/CMakeLists.txt
TEST_CASE("XLINK_LEVEL is case insensitive") {
    REQUIRE(dai::initialize());
    REQUIRE(MVLOGLEVEL(default) == MVLOG_DEBUG);
}
