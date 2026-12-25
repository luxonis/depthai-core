#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

class AffinePositions {
    double inverse[6];                  // Output to source
    std::vector<int> columnX, columnY;  // 10 fraction bits, remapRow uses the upper 5

   public:
    AffinePositions(const double* sourceToOutput, int width) : columnX(width), columnY(width) {
        double d = sourceToOutput[0] * sourceToOutput[4] - sourceToOutput[1] * sourceToOutput[3];
        d = d != 0 ? 1. / d : 0;  // Same order of operations as cv::warpAffine: the rounding depends on it
        inverse[0] = sourceToOutput[4] * d;
        inverse[1] = sourceToOutput[1] * -d;
        inverse[3] = sourceToOutput[3] * -d;
        inverse[4] = sourceToOutput[0] * d;
        inverse[2] = -inverse[0] * sourceToOutput[2] - inverse[1] * sourceToOutput[5];
        inverse[5] = -inverse[3] * sourceToOutput[2] - inverse[4] * sourceToOutput[5];
        for(int x = 0; x < width; ++x) {
            columnX[x] = int(lrint(inverse[0] * x * 1024));
            columnY[x] = int(lrint(inverse[3] * x * 1024));
        }
    }

    void row(int y, int width, int16_t* __restrict positions, uint16_t* __restrict fractions) const {
        constexpr int kHalf = 16;  // Rounds to the nearest 1/32 pixel
        const int rowX = int(lrint((inverse[1] * y + inverse[2]) * 1024)) + kHalf;
        const int rowY = int(lrint((inverse[4] * y + inverse[5]) * 1024)) + kHalf;
        int x = 0;
#ifdef __aarch64__
        const int32x4_t startX = vdupq_n_s32(rowX), startY = vdupq_n_s32(rowY);
        const uint16x8_t mask = vdupq_n_u16(31);
        for(; x + 8 <= width; x += 8) {
            const int32x4_t x0 = vaddq_s32(startX, vld1q_s32(&columnX[x])), x1 = vaddq_s32(startX, vld1q_s32(&columnX[x + 4]));
            const int32x4_t y0 = vaddq_s32(startY, vld1q_s32(&columnY[x])), y1 = vaddq_s32(startY, vld1q_s32(&columnY[x + 4]));
            vst2q_s16(positions + 2 * x, (int16x8x2_t{vqshrn_high_n_s32(vqshrn_n_s32(x0, 10), x1, 10), vqshrn_high_n_s32(vqshrn_n_s32(y0, 10), y1, 10)}));
            const uint16x8_t fracX = vreinterpretq_u16_s16(vshrn_high_n_s32(vshrn_n_s32(x0, 5), x1, 5));
            const uint16x8_t fracY = vreinterpretq_u16_s16(vshrn_high_n_s32(vshrn_n_s32(y0, 5), y1, 5));
            vst1q_u16(fractions + x, vsliq_n_u16(vandq_u16(fracX, mask), vandq_u16(fracY, mask), 5));
        }
#endif
        for(; x < width; ++x) {
            const int sourceX = (rowX + columnX[x]) >> 5, sourceY = (rowY + columnY[x]) >> 5;
            positions[2 * x] = int16_t(std::clamp(sourceX >> 5, -32768, 32767));
            positions[2 * x + 1] = int16_t(std::clamp(sourceY >> 5, -32768, 32767));
            fractions[x] = uint16_t((sourceY & 31) << 5 | (sourceX & 31));
        }
    }
};
}  // namespace gate
}  // namespace dai
