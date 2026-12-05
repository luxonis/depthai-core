#include <catch2/catch_all.hpp>
#include <cstdint>
#include <vector>

#include "beta/utilities/FastSAM/FastSAMUtils.hpp"

TEST_CASE("FastSAM mergeMasks rejects 256 masks instead of colliding instance 255 with the background sentinel", "[fastsam]") {
    using dai::beta::utilities::FastSAMUtils::mergeMasks;

    constexpr std::size_t height = 2;
    constexpr std::size_t width = 2;
    constexpr std::size_t maskCount = 256;

    std::vector<std::uint8_t> masks(maskCount * height * width, 0);
    // Only instance 255 (the last mask) covers any pixel.
    for(std::size_t p = 0; p < height * width; ++p) {
        masks[(maskCount - 1) * height * width + p] = 1;
    }

    REQUIRE_THROWS(mergeMasks(masks, maskCount, height, width));
}

TEST_CASE("FastSAM mergeMasks accepts exactly 255 masks", "[fastsam]") {
    using dai::beta::utilities::FastSAMUtils::mergeMasks;

    constexpr std::size_t height = 2;
    constexpr std::size_t width = 2;
    constexpr std::size_t maskCount = 255;

    std::vector<std::uint8_t> masks(maskCount * height * width, 0);
    for(std::size_t p = 0; p < height * width; ++p) {
        masks[(maskCount - 1) * height * width + p] = 1;
    }

    const auto merged = mergeMasks(masks, maskCount, height, width);
    REQUIRE(merged[0] == static_cast<std::uint8_t>(maskCount - 1));
}
