#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

#include "pipeline/node/NeuralDepth/DepthRows.hpp"

namespace {

constexpr float INF = std::numeric_limits<float>::infinity();
constexpr float NOT_A_NUMBER = std::numeric_limits<float>::quiet_NaN();
const std::vector<float> SPECIAL_VALUES = {0.f, -0.f, 0.5f, 1.f, 10.f, -3.f, 1e-7f, 6.5e4f, INF, -INF, NOT_A_NUMBER};

std::vector<float> randomRow(std::mt19937& random, int width, float max) {
    std::vector<float> row(width);
    for(auto& value : row) {
        value = random() % 4 ? std::uniform_real_distribution<float>(0.f, max)(random) : SPECIAL_VALUES[random() % SPECIAL_VALUES.size()];
    }
    return row;
}

}  // namespace

TEST_CASE("RVC4 NeuralDepth reads the 8-bit network outputs with their zero point and scale", "[NeuralDepthRows]") {
    for(int width = 1; width <= 256; ++width) {
        std::vector<uint8_t> quantized(width);
        for(int col = 0; col < width; ++col) quantized[col] = 255 - col;
        std::vector<float> values(width);
        dai::gate::dequantizeRow(quantized.data(), values.data(), width, 3.f, 0.25f);
        for(int col = 0; col < width; ++col) {
            INFO("width " << width << ", column " << col);
            REQUIRE(values[col] == (252 - col) * 0.25f);
        }
    }
}

TEST_CASE("RVC4 NeuralDepth keeps the disparities with enough confidence and a low edge value", "[NeuralDepthRows]") {
    std::mt19937 random(1);
    for(int round = 0; round < 20000; ++round) {
        const int width = 1 + random() % 100;
        const auto confidence = randomRow(random, width, 1.f), edge = randomRow(random, width, 255.f);
        const float minConfidence = (random() % 256) / 255.f, maxEdge = random() % 256;
        auto disparity = randomRow(random, width, 192.f);
        for(auto& value : disparity) value = value != value ? 0.f : value;
        auto expected = disparity;
        for(int col = 0; col < width; ++col) {
            if(confidence[col] < minConfidence) expected[col] = 0.f;
            if(edge[col] > maxEdge) expected[col] = 0.f;
        }
        dai::gate::invalidateRow(disparity.data(), confidence.data(), edge.data(), width, minConfidence, maxEdge);
        INFO("round " << round << ": width " << width << ", least confidence " << minConfidence << ", largest edge " << maxEdge);
        REQUIRE(disparity == expected);
    }
}

TEST_CASE("RVC4 NeuralDepth depth is zero without a disparity and outside of 16 bits", "[NeuralDepthRows]") {
    std::mt19937 random(1);
    for(int round = 0; round < 20000; ++round) {
        const int width = 1 + random() % 100;
        const auto disparity = randomRow(random, width, 192.f);
        const float multiplier = round % 50 ? std::uniform_real_distribution<float>(1.f, 1e6f)(random) : 0.f;
        std::vector<uint16_t> expected(width), depth(width);
        for(int col = 0; col < width; ++col) {
            const float value = disparity[col] == 0.f ? 0.f : multiplier / disparity[col];
            expected[col] = value >= 0.f && value <= 65535.f ? static_cast<uint16_t>(value) : 0;
        }
        dai::gate::disparityToDepthRow(disparity.data(), depth.data(), width, multiplier);
        INFO("round " << round << ": width " << width << ", multiplier " << multiplier);
        REQUIRE(depth == expected);
    }
}
