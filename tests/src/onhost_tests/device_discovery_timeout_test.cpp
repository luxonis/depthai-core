#include <catch2/catch_all.hpp>
#include <chrono>

#include "depthai/depthai.hpp"

TEST_CASE("device discovery with no matching device finishes without a full timeout retry") {
    using namespace std::chrono;
    using namespace std::chrono_literals;

    dai::initialize();
    for(const auto timeout : {50ms, 250ms}) {
        const auto start = steady_clock::now();
        const auto [found, device] = dai::Device::getAnyAvailableDevice(timeout);
        const auto elapsed = duration_cast<milliseconds>(steady_clock::now() - start);
        CAPTURE(timeout.count(), elapsed.count());
        CHECK_FALSE(found);
        CHECK(elapsed < timeout + 200ms);
    }
}
