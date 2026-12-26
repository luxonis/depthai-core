#pragma once

#include <cstdint>

namespace dai {
namespace gate {

inline void dequantizeRow(const uint8_t* quantized, float* values, int width, float zeroPoint, float scale) {
    for(int col = 0; col < width; ++col) {
        values[col] = (quantized[col] - zeroPoint) * scale;
    }
}

inline void invalidateRow(float* disparity, const float* confidence, const float* edge, int width, float minConfidence, float maxEdge) {
    for(int col = 0; col < width; ++col) {
        const bool invalid = (confidence[col] < minConfidence) | (edge[col] > maxEdge);
        disparity[col] = invalid ? 0.f : disparity[col];
    }
}

inline void disparityToDepthRow(const float* disparity, uint16_t* depth, int width, float disparityToDepthMultiplier) {
    constexpr float MAX_DEPTH = 65535.f;
    for(int col = 0; col < width; ++col) {
        const float value = disparityToDepthMultiplier / disparity[col];
        const float inRange = (value >= 0.f) & (value <= MAX_DEPTH) ? value : 0.f;
        depth[col] = static_cast<uint16_t>(static_cast<int32_t>(inRange));
    }
}

}  // namespace gate
}  // namespace dai
