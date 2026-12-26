#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <cstdlib>
#include <random>
#include <vector>

#include "pipeline/node/StereoDepth/DisparityRows.hpp"

namespace {

using Row = std::vector<uint16_t>;

enum Values { ANY_16_BIT, ANY_DISPARITY, SIMILAR_DISPARITIES, VALUES_COUNT };

Row randomRow(std::mt19937& random, int width, int values) {
    Row row(width);
    for(auto& value : row) value = values == ANY_16_BIT ? random() : values == ANY_DISPARITY ? random() % 2048 : 300 + random() % 80;
    return row;
}

}  // namespace

TEST_CASE("RVC4 left-right check keeps the mean of the disparities that match", "[DisparityRows]") {
    std::mt19937 random(1);
    for(int round = 0; round < 20000; ++round) {
        const int width = 1 + random() % 200, values = round % VALUES_COUNT;
        const uint32_t threshold = round % 5 ? random() % 11 : random() % 4097;
        const bool rightToLeft = random() % 2;
        const Row input = randomRow(random, width, values), other = randomRow(random, width, values);
        Row expected(width), output = input;
        for(int col = 0; col < width; ++col) {
            const int value = static_cast<int16_t>(input[col]);
            const int match = rightToLeft ? col + value / 16 : col - value / 16;
            const int otherValue = match > 0 && match < width ? static_cast<int16_t>(other[match]) : 0;
            const int difference = std::abs(value - otherValue);
            expected[col] = difference < 32768 && difference < int(threshold * 16) ? (value + otherValue) / 2 : 0;
        }
        dai::gate::leftRightCheckRow(output.data(), other.data(), width, threshold, rightToLeft);
        INFO("round " << round << ": width " << width << ", threshold " << threshold << ", right to left " << rightToLeft);
        REQUIRE(output == expected);
    }
}

TEST_CASE("RVC4 merge takes the half size disparity where the full size one cannot reach", "[DisparityRows]") {
    std::mt19937 random(1);
    for(int round = 0; round < 20000; ++round) {
        const int width = 2 * (1 + random() % 100), values = round % VALUES_COUNT;
        const Row input = randomRow(random, width, values), half = randomRow(random, width / 2, values);
        const uint16_t maxFull = values == SIMILAR_DISPARITIES ? 600 + random() % 160 : 63 * 16;
        Row expected = input, output = input;
        for(int col = 0; col < width; ++col) {
            const uint16_t doubled = 2 * half[col / 2];
            if(doubled > maxFull) expected[col] = doubled;
        }
        dai::gate::combineRow(output.data(), half.data(), width, maxFull);
        INFO("round " << round << ": width " << width << ", largest full size disparity " << maxFull);
        REQUIRE(output == expected);
    }
}
