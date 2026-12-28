#include <catch2/catch_all.hpp>
#include <clocale>

#include "XLink/XLinkLog.h"
#include "depthai/utility/Initialization.hpp"

// ctest runs this with XLINK_LEVEL=INFO (upper case), see tests/CMakeLists.txt
TEST_CASE("XLINK_LEVEL is case insensitive") {
    std::setlocale(LC_CTYPE, "tr_TR.UTF-8");  // Where installed: tolower('I') is not 'i' in this locale
    REQUIRE(dai::initialize());
    REQUIRE(MVLOGLEVEL(default) == MVLOG_INFO);
}
