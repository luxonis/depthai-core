#include <catch2/catch_all.hpp>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

TEST_CASE("Warp rejects a mesh that does not span a row and a column", "[warp]") {
    auto warp = std::make_shared<dai::node::Warp>();
    const auto [width, height] = GENERATE(std::make_pair(1, 2), std::make_pair(2, 1), std::make_pair(1, 1), std::make_pair(0, 0), std::make_pair(-2, -2));
    CAPTURE(width, height);
    const std::vector<dai::Point2f> points(16, dai::Point2f{1, 1});
    REQUIRE_THROWS_AS(warp->setWarpMesh(points, width, height), std::invalid_argument);
    REQUIRE(warp->properties.meshUri.empty());
    REQUIRE(warp->properties.meshWidth == 0);
    REQUIRE(warp->properties.meshHeight == 0);
}

TEST_CASE("Warp rejects a mesh whose point count overflows an int", "[warp]") {
    auto warp = std::make_shared<dai::node::Warp>();
    const int side = std::numeric_limits<int>::max() / 2;
    REQUIRE_THROWS_AS(warp->setWarpMesh(std::vector<std::pair<float, float>>(4), side, side), std::invalid_argument);
    REQUIRE(warp->properties.meshUri.empty());
}

TEST_CASE("Warp accepts the smallest mesh", "[warp]") {
    auto warp = std::make_shared<dai::node::Warp>();
    warp->setWarpMesh(std::vector<dai::Point2f>{{0, 0}, {9, 0}, {0, 9}, {9, 9}}, 2, 2);
    REQUIRE_FALSE(warp->properties.meshUri.empty());
    REQUIRE(warp->properties.meshWidth == 2);
    REQUIRE(warp->properties.meshHeight == 2);
}
