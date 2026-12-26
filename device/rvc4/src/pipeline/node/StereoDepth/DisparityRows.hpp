#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdlib>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

constexpr int DISPARITY_PER_PIXEL = 16;

#ifdef __aarch64__
namespace neon {

inline int16x8_t divideBy16TowardsZero(int16x8_t value) {
    const uint16x8_t roundUpNegative = vshrq_n_u16(vreinterpretq_u16_s16(vshrq_n_s16(value, 15)), 12);
    return vshrq_n_s16(vaddq_s16(value, vreinterpretq_s16_u16(roundUpNegative)), 4);
}

inline int16x8_t meanTowardsZero(int16x8_t a, int16x8_t b) {
    const int16x8_t roundedDown = vhaddq_s16(a, b);
    const int16x8_t isNegative = vreinterpretq_s16_u16(vshrq_n_u16(vreinterpretq_u16_s16(roundedDown), 15));
    return vaddq_s16(roundedDown, vandq_s16(veorq_s16(a, b), isNegative));
}

inline uint64_t lookUpFour(const uint16_t* row, uint64_t columns) {
    return uint64_t(row[columns & 0xFFFF]) | uint64_t(row[(columns >> 16) & 0xFFFF]) << 16 | uint64_t(row[(columns >> 32) & 0xFFFF]) << 32
           | uint64_t(row[columns >> 48]) << 48;
}

inline uint16x8_t lookUpEight(const uint16_t* row, uint16x8_t columns) {
    const uint64x2_t halves = vreinterpretq_u64_u16(columns);
    return vreinterpretq_u16_u64(
        vcombine_u64(vcreate_u64(lookUpFour(row, vgetq_lane_u64(halves, 0))), vcreate_u64(lookUpFour(row, vgetq_lane_u64(halves, 1)))));
}

}  // namespace neon
#endif

inline void leftRightCheckRow(uint16_t* disparity, const uint16_t* otherDisparity, int32_t width, uint32_t thresholdPixels, bool primarySearchR2L) {
    const uint32_t limit = thresholdPixels * DISPARITY_PER_PIXEL;
    int32_t col = 0;
#ifdef __aarch64__
    static constexpr int16_t FIRST_COLUMNS[8] = {0, 1, 2, 3, 4, 5, 6, 7};
    const uint16x8_t limits = vdupq_n_u16(std::min<uint32_t>(limit, 32768));
    const int16x8_t direction = vdupq_n_s16(primarySearchR2L ? 1 : -1);
    const int16x8_t widths = vdupq_n_s16(width);
    int16x8_t columns = vld1q_s16(FIRST_COLUMNS);
    for(; col + 8 <= width; col += 8, columns = vaddq_s16(columns, vdupq_n_s16(8))) {
        const int16x8_t value = vreinterpretq_s16_u16(vld1q_u16(disparity + col));
        const int16x8_t match = vmlaq_s16(columns, neon::divideBy16TowardsZero(value), direction);
        const uint16x8_t inside = vandq_u16(vcgtzq_s16(match), vcltq_s16(match, widths));
        const uint16x8_t found = neon::lookUpEight(otherDisparity, vandq_u16(vreinterpretq_u16_s16(match), inside));
        const int16x8_t other = vreinterpretq_s16_u16(vandq_u16(found, inside));
        const uint16x8_t keep = vcltq_u16(vreinterpretq_u16_s16(vabdq_s16(value, other)), limits);
        vst1q_u16(disparity + col, vandq_u16(vreinterpretq_u16_s16(neon::meanTowardsZero(value, other)), keep));
    }
#endif
    for(; col < width; ++col) {
        const int16_t value = disparity[col];
        const int32_t match = primarySearchR2L ? col + value / DISPARITY_PER_PIXEL : col - value / DISPARITY_PER_PIXEL;
        const int16_t other = match > 0 && match < width ? otherDisparity[match] : 0;
        const int16_t difference = std::abs(value - other);
        disparity[col] = limit > uint32_t(difference) ? (value + other) / 2 : 0;
    }
}

inline void combineRow(uint16_t* fullSize, const uint16_t* halfSize, int32_t width, uint16_t maxFullSize) {
    int32_t col = 0;
#ifdef __aarch64__
    for(; col + 16 <= width; col += 16) {
        const uint16x8_t doubled = vshlq_n_u16(vld1q_u16(halfSize + col / 2), 1);
        const uint16x8x2_t wide = vzipq_u16(doubled, doubled);
        for(int i = 0; i < 2; ++i) {
            uint16_t* out = fullSize + col + 8 * i;
            vst1q_u16(out, vbslq_u16(vcgtq_u16(wide.val[i], vdupq_n_u16(maxFullSize)), wide.val[i], vld1q_u16(out)));
        }
    }
#endif
    for(; col < width; ++col) {
        const uint16_t doubled = 2 * halfSize[col / 2];
        if(doubled > maxFullSize) fullSize[col] = doubled;
    }
}

}  // namespace gate
}  // namespace dai
