#include <catch2/catch_test_macros.hpp>
#include <vector>

#include "camera/IspRouteAllocator.hpp"

// A raw-only camera got the realtime route with no error when both IFE-lites were taken
TEST_CASE("ISP route allocator refuses a raw-only camera when no IFE-lite is free", "[IspRouteAllocator]") {
    std::vector<dai::IspSensorRequest> fleet;
    for(int socket = 0; socket < 3; socket++) {
        dai::IspSensorRequest request;
        request.socket = socket;
        request.width = 656;
        request.height = 248;
        request.fps = 27.0f;
        request.rawOnly = true;
        fleet.push_back(request);
    }
    const auto decisions = dai::IspRouteAllocator::allocate(fleet);
    REQUIRE(decisions.size() == 3);
    CHECK(decisions.at(0).error.empty());
    CHECK(decisions.at(1).error.empty());
    CHECK(decisions.at(2).error == "no IFE-lite is free for this raw-only camera");

    fleet.pop_back();
    for(const auto& [socket, decision] : dai::IspRouteAllocator::allocate(fleet)) CHECK(decision.error.empty());
}
