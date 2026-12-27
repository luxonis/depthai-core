#pragma once

#include <algorithm>
#include <cstdint>
#include <cstring>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace detail {

struct RemapSource {
    const uint8_t* data;
    int64_t stride;
    int width, height;
    const uint8_t* border;  // One value per channel
};

inline int reflectedPosition(int position, int size) {
    while(unsigned(position) >= unsigned(size)) position = position < 0 ? -position - 1 : 2 * size - 1 - position;
    return position;
}

template <int CHANNELS, bool REFLECT>
inline void remapPixel(const RemapSource& source, int x, int y, int fraction, uint8_t* output) {
    const int right = fraction & 31, down = fraction >> 5;
    const auto at = [&](int column, int row, int channel) -> int {
        if constexpr(REFLECT) {
            column = reflectedPosition(column, source.width);
            row = reflectedPosition(row, source.height);
        }
        const bool inside = unsigned(column) < unsigned(source.width) && unsigned(row) < unsigned(source.height);
        return inside ? source.data[row * source.stride + column * CHANNELS + channel] : source.border[channel];
    };
    for(int c = 0; c < CHANNELS; ++c) {
        const int upper = at(x, y, c) * (32 - right) + at(x + 1, y, c) * right;
        const int lower = at(x, y + 1, c) * (32 - right) + at(x + 1, y + 1, c) * right;
        output[c] = (upper * (32 - down) + lower * down + 512) >> 10;
    }
}

#ifdef __aarch64__
template <typename T>
inline T loadUnaligned(const uint8_t* data) {
    T value;
    std::memcpy(&value, data, sizeof(T));
    return value;
}

inline uint16x8_t blendRowsAndRound(uint16x8_t upper, uint16x8_t lower, uint16x8_t upperWeight, uint16x8_t lowerWeight) {
    const uint32x4_t low = vmlal_u16(vmull_u16(vget_low_u16(upper), vget_low_u16(upperWeight)), vget_low_u16(lower), vget_low_u16(lowerWeight));
    const uint32x4_t high = vmlal_high_u16(vmull_high_u16(upper, upperWeight), lower, lowerWeight);
    return vrshrn_high_n_u32(vrshrn_n_u32(low, 10), high, 10);
}

inline void remapEightInside1(const RemapSource& source, const uint32_t* upperLeftOffsets, uint16x8_t right, uint16x8_t down, uint8_t* output) {
    const auto loadPairs = [&](const uint8_t* row) {  // The left and right neighbour of each pixel
        const auto four = [&](const uint32_t* offset) {
            uint16x4_t pairs = vdup_n_u16(loadUnaligned<uint16_t>(row + offset[0]));
            pairs = vset_lane_u16(loadUnaligned<uint16_t>(row + offset[1]), pairs, 1);
            pairs = vset_lane_u16(loadUnaligned<uint16_t>(row + offset[2]), pairs, 2);
            return vset_lane_u16(loadUnaligned<uint16_t>(row + offset[3]), pairs, 3);
        };
        return vreinterpretq_u8_u16(vcombine_u16(four(upperLeftOffsets), four(upperLeftOffsets + 4)));
    };
    const uint16x8_t k32 = vdupq_n_u16(32);
    const uint8x16_t weights = vreinterpretq_u8_u16(vorrq_u16(vsubq_u16(k32, right), vshlq_n_u16(right, 8)));
    const auto blendColumns = [&](uint8x16_t pairs) { return vpaddq_u16(vmull_u8(vget_low_u8(pairs), vget_low_u8(weights)), vmull_high_u8(pairs, weights)); };
    const uint16x8_t upper = blendColumns(loadPairs(source.data)), lower = blendColumns(loadPairs(source.data + source.stride));
    vst1_u8(output, vmovn_u16(blendRowsAndRound(upper, lower, vsubq_u16(k32, down), down)));
}

inline void remapEightInside2(const RemapSource& source, const uint32_t* upperLeftOffsets, uint16x8_t right, uint16x8_t down, uint8_t* output) {
    const auto loadFour = [](const uint8_t* row, const uint32_t* offset) {  // Alternating left and right neighbours, 2 channels each
        uint32x4_t pairs = vdupq_n_u32(loadUnaligned<uint32_t>(row + offset[0]));
        pairs = vsetq_lane_u32(loadUnaligned<uint32_t>(row + offset[1]), pairs, 1);
        pairs = vsetq_lane_u32(loadUnaligned<uint32_t>(row + offset[2]), pairs, 2);
        return vreinterpretq_u16_u32(vsetq_lane_u32(loadUnaligned<uint32_t>(row + offset[3]), pairs, 3));
    };
    const uint8x16_t rightWeight = vreinterpretq_u8_u16(vmulq_n_u16(right, 257)), leftWeight = vsubq_u8(vdupq_n_u8(32), rightWeight);
    const auto blendColumns = [&](const uint8_t* row) {
        const uint16x8_t first = loadFour(row, upperLeftOffsets), second = loadFour(row, upperLeftOffsets + 4);
        const uint8x16_t left = vreinterpretq_u8_u16(vuzp1q_u16(first, second)), next = vreinterpretq_u8_u16(vuzp2q_u16(first, second));
        const uint16x8_t low = vmlal_u8(vmull_u8(vget_low_u8(left), vget_low_u8(leftWeight)), vget_low_u8(next), vget_low_u8(rightWeight));
        return uint16x8x2_t{{low, vmlal_high_u8(vmull_high_u8(left, leftWeight), next, rightWeight)}};
    };
    const uint16x8x2_t upper = blendColumns(source.data), lower = blendColumns(source.data + source.stride);
    const uint16x8_t up = vsubq_u16(vdupq_n_u16(32), down);
    const uint16x8_t low = blendRowsAndRound(upper.val[0], lower.val[0], vzip1q_u16(up, up), vzip1q_u16(down, down));
    const uint16x8_t high = blendRowsAndRound(upper.val[1], lower.val[1], vzip2q_u16(up, up), vzip2q_u16(down, down));
    vst1q_u8(output, vmovn_high_u16(vmovn_u16(low), high));
}

inline void remapEightInside3(const RemapSource& source, const uint32_t* upperLeftOffsets, uint16x8_t right, uint16x8_t down, uint8_t* output) {
    const auto fourTimes = [](uint16x8_t values) {  // One vector for two pixels: 3 channels and one unused lane each
        const uint16x8_t low = vzip1q_u16(values, values), high = vzip2q_u16(values, values);
        const uint32x4_t low32 = vreinterpretq_u32_u16(low), high32 = vreinterpretq_u32_u16(high);
        return uint16x8x4_t{{vreinterpretq_u16_u32(vzip1q_u32(low32, low32)),
                             vreinterpretq_u16_u32(vzip2q_u32(low32, low32)),
                             vreinterpretq_u16_u32(vzip1q_u32(high32, high32)),
                             vreinterpretq_u16_u32(vzip2q_u32(high32, high32))}};
    };
    const uint16x8_t k32 = vdupq_n_u16(32);
    const uint16x8x4_t columnWeights = fourTimes(vorrq_u16(vsubq_u16(k32, right), vshlq_n_u16(right, 8))), lowerWeights = fourTimes(down);
    static const uint8_t kNeighbours[16] = {0, 3, 1, 4, 2, 5, 6, 7, 8, 11, 9, 12, 10, 13, 14, 15};  // Left and right value of each channel side by side
    const uint8x16_t neighbours = vld1q_u8(kNeighbours);
    const auto blendTwo = [&](int pair) {
        const uint32_t* offsets = upperLeftOffsets + 2 * pair;
        const uint8x16_t weights = vreinterpretq_u8_u16(columnWeights.val[pair]);
        const auto blendColumns = [&](const uint8_t* row) {
            const uint8x16_t values = vqtbl1q_u8(vcombine_u8(vld1_u8(row + offsets[0]), vld1_u8(row + offsets[1])), neighbours);
            return vpaddq_u16(vmull_u8(vget_low_u8(values), vget_low_u8(weights)), vmull_high_u8(values, weights));
        };
        const uint16x8_t upper = blendColumns(source.data), lower = blendColumns(source.data + source.stride);
        return blendRowsAndRound(upper, lower, vsubq_u16(k32, lowerWeights.val[pair]), lowerWeights.val[pair]);
    };
    const uint8x16_t first = vmovn_high_u16(vmovn_u16(blendTwo(0)), blendTwo(1)), second = vmovn_high_u16(vmovn_u16(blendTwo(2)), blendTwo(3));
    static const uint8_t kUsed[24] = {0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14, 16, 17, 18, 20, 21, 22, 24, 25, 26, 28, 29, 30};
    const uint8x16x2_t pixels{{first, second}};
    vst1q_u8(output, vqtbl2q_u8(pixels, vld1q_u8(kUsed)));
    vst1_u8(output + 16, vqtbl2_u8(pixels, vld1_u8(kUsed + 16)));
}
#endif

template <int CHANNELS, bool REFLECT = false>  // REFLECT: mirrors positions outside of the picture as cv::BORDER_REFLECT, without it they get the border
void remapRow(const RemapSource& source,
              const int16_t* positions,   // x and y, CV_16SC2 of cv::convertMaps
              const uint16_t* fractions,  // y << 5 | x, CV_16UC1 of cv::convertMaps
              uint8_t* output,
              int count) {
    static_assert(CHANNELS >= 1 && CHANNELS <= 3);
    int i = 0;
#ifdef __aarch64__
    constexpr int kColumns = CHANNELS == 3 ? 3 : 2;  // Columns that one load reads: with 3 channels it is 8 bytes
    const uint16x8_t limitX = vdupq_n_u16(std::clamp(source.width + 1 - kColumns, 0, 32768)), limitY = vdupq_n_u16(std::clamp(source.height - 1, 0, 32768));
    const uint16x8_t width = vdupq_n_u16(std::min(source.width, 32768)), height = vdupq_n_u16(std::min(source.height, 32768)), one = vdupq_n_u16(1);
    for(; i + 8 <= count; i += 8) {
        const uint16x8x2_t xy = vld2q_u16((const uint16_t*)positions + 2 * i);
        const uint16x8_t x = xy.val[0], y = xy.val[1];
        const uint16x8_t inside = vandq_u16(vcltq_u16(x, limitX), vcltq_u16(y, limitY));  // Unsigned: negative positions are above every limit
        if(vminvq_u16(inside) == 0) {
            const uint16x8_t outside = vorrq_u16(vcgtq_u16(vaddq_u16(x, one), width), vcgtq_u16(vaddq_u16(y, one), height));  // -1 still blends with the edge
            if(!REFLECT && vminvq_u16(outside) != 0) {
                for(int k = i; k < i + 8; ++k) std::copy_n(source.border, CHANNELS, output + CHANNELS * k);
                continue;
            }
            for(int k = i; k < i + 8; ++k) remapPixel<CHANNELS, REFLECT>(source, positions[2 * k], positions[2 * k + 1], fractions[k], output + CHANNELS * k);
            continue;
        }
        uint32_t offsets[8];
        vst1q_u32(offsets, vmlaq_n_u32(vmull_n_u16(vget_low_u16(x), CHANNELS), vmovl_u16(vget_low_u16(y)), uint32_t(source.stride)));
        vst1q_u32(offsets + 4, vmlaq_n_u32(vmull_high_n_u16(x, CHANNELS), vmovl_high_u16(y), uint32_t(source.stride)));
        const uint16x8_t fraction = vld1q_u16(fractions + i), right = vandq_u16(fraction, vdupq_n_u16(31)), down = vshrq_n_u16(fraction, 5);
        if constexpr(CHANNELS == 1) {
            remapEightInside1(source, offsets, right, down, output + i);
        } else if constexpr(CHANNELS == 2) {
            remapEightInside2(source, offsets, right, down, output + 2 * i);
        } else {
            remapEightInside3(source, offsets, right, down, output + 3 * i);
        }
    }
#endif
    for(; i < count; ++i) remapPixel<CHANNELS, REFLECT>(source, positions[2 * i], positions[2 * i + 1], fractions[i], output + CHANNELS * i);
}

inline void remapRow(int channels, const RemapSource& source, const int16_t* positions, const uint16_t* fractions, uint8_t* output, int count) {
    if(channels == 1) {
        remapRow<1>(source, positions, fractions, output, count);
    } else if(channels == 2) {
        remapRow<2>(source, positions, fractions, output, count);
    } else {
        remapRow<3>(source, positions, fractions, output, count);
    }
}

}  // namespace detail
}  // namespace dai
