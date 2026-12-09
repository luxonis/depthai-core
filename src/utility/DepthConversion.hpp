#pragma once

#include <cstdint>

namespace dai {
namespace utility {

inline std::uint16_t disparityToDepthU16(float disparityToDepthMultiplier, float disparity) {
    if(disparity == 0.f) return 0;
    const float depth = disparityToDepthMultiplier / disparity;
    if(!(depth >= 0.f && depth <= 65535.f)) return 0;  // A RAW16 depth frame cannot hold the value: invalid depth. Also NaN.
    return static_cast<std::uint16_t>(depth);
}

}  // namespace utility
}  // namespace dai
