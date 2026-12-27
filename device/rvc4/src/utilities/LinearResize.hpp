#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>
#include <utility>
#include <vector>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {

enum class ResizeWeights {  // The three ways in which cv::resize rounds on the camera (OpenCV 4.5.5), up to 4 levels apart
    GENERIC_11_BIT,         // Two channels, or a side below 8 pixels
    CAROTENE_11_BIT,        // One channel, up to 2x smaller (Carotene is OpenCV's ARM library)
    CAROTENE_7_BIT,         // One channel, all other scales
};

inline ResizeWeights resizeWeights(const cv::Mat& source, const cv::Mat& output) {
    if(source.channels() != 1 || source.cols < 8 || output.cols < 8 || output.rows < 8) return ResizeWeights::GENERIC_11_BIT;
    const float scaleX = float(1. / (double(output.cols) / source.cols)), scaleY = float(1. / (double(output.rows) / source.rows));
    const bool enlarges = scaleX <= 1.f && scaleY <= 1.f;
    return !enlarges && scaleX <= 2.f && scaleY <= 2.f && source.cols >= 16 ? ResizeWeights::CAROTENE_11_BIT : ResizeWeights::CAROTENE_7_BIT;
}

struct ResizeAxis {
    std::vector<int> first, second;  // The two source values that each output value blends
    std::vector<int16_t> firstWeight, secondWeight;
};

inline ResizeAxis makeResizeAxis(ResizeWeights weights, int sourceSize, int outputSize, bool columns, int channels) {
    ResizeAxis axis;
    const double scale = 1. / (double(outputSize) / sourceSize);
    const float scaleF = float(scale), offset = 0.5f * scaleF - 0.5f;
    const bool generic = weights == ResizeWeights::GENERIC_11_BIT, sevenBit = weights == ResizeWeights::CAROTENE_7_BIT;
    for(int i = 0; i < outputSize; ++i) {
        const float position = generic ? float((i + 0.5) * scale - 0.5) : std::fma(scaleF, float(i), offset);
        const int first = columns && !generic && !sevenBit ? int(position) : int(std::floor(position));
        int firstWeight, secondWeight;
        if(generic) {
            const float fraction = position - first;
            firstWeight = int(lrintf((1.f - fraction) * 2048));
            secondWeight = int(lrintf(fraction * 2048));
        } else {
            const float share = first + 1 - position;
            firstWeight = sevenBit ? int(share * 128) : int(std::floor(share * 2048 + 0.5f));
            secondWeight = (sevenBit ? 128 : 2048) - firstWeight;
        }
        for(int c = 0; c < channels; ++c) {
            axis.first.push_back(std::clamp(first, 0, sourceSize - 1) * channels + c);
            axis.second.push_back(std::clamp(first + 1, 0, sourceSize - 1) * channels + c);
            axis.firstWeight.push_back(int16_t(firstWeight));
            axis.secondWeight.push_back(int16_t(secondWeight));
        }
    }
    return axis;
}

class ResizeColumns {
    ResizeAxis axis;
    int count;
    bool sameWidth;

#ifdef __aarch64__
    int registers = 4;           // 16 byte registers that hold all source values of 8 output values
    std::vector<int> start;      // First source byte in the registers, one per 8 output values
    std::vector<uint8_t> index;  // Position of the 8 first and the 8 second values in the registers

    uint8x16_t loadEight(const uint8_t* source, int x) const {
        const uint8_t* data = source + start[x / 8];
        const uint8x16_t positions = vld1q_u8(&index[2 * x]);
        if(registers == 1) return vqtbl1q_u8(vld1q_u8(data), positions);
        if(registers == 2) return vqtbl2q_u8(vld1q_u8_x2(data), positions);
        return vqtbl4q_u8(vld1q_u8_x4(data), positions);
    }
#endif

   public:
    bool supported = true;

    ResizeColumns(ResizeWeights weights, int sourceSize, int outputSize, int channels) : count(outputSize * channels), sameWidth(sourceSize == outputSize) {
        if(sameWidth) return;
        axis = makeResizeAxis(weights, sourceSize, outputSize, true, channels);
#ifdef __aarch64__
        int span = 0;
        for(int x = 0; x + 8 <= count; x += 8) span = std::max(span, axis.second[x + 7] + 1 - axis.first[x]);
        if(span <= 32) registers = span <= 16 ? 1 : 2;
        const int lastStart = sourceSize * channels - 16 * registers;
        supported = span <= 64 && lastStart >= 0;
        if(!supported) return;
        for(int x = 0; x + 8 <= count; x += 8) {
            start.push_back(std::min(axis.first[x], lastStart));
            for(int k = x; k < x + 8; ++k) index.push_back(uint8_t(axis.first[k] - start.back()));
            for(int k = x; k < x + 8; ++k) index.push_back(uint8_t(axis.second[k] - start.back()));
        }
#endif
    }

    void blend7Bit(const uint8_t* source, uint8_t* output) const {
        int x = 0;
#ifdef __aarch64__
        for(; x + 8 <= count; x += 8) {
            const uint8x16_t values = loadEight(source, x);
            const uint8x8_t firstWeight = vqmovun_s16(vld1q_s16(&axis.firstWeight[x])), secondWeight = vqmovun_s16(vld1q_s16(&axis.secondWeight[x]));
            vst1_u8(output + x, vrshrn_n_u16(vmlal_u8(vmull_u8(vget_low_u8(values), firstWeight), vget_high_u8(values), secondWeight), 7));
        }
#endif
        for(; x < count; ++x) output[x] = uint8_t((source[axis.first[x]] * axis.firstWeight[x] + source[axis.second[x]] * axis.secondWeight[x] + 64) >> 7);
    }

    void blend11Bit(const uint8_t* source, int16_t* output) const {
        int x = 0;
#ifdef __aarch64__
        for(; sameWidth && x + 8 <= count; x += 8) vst1q_s16(output + x, vreinterpretq_s16_u16(vshll_n_u8(vld1_u8(source + x), 7)));
        for(; !sameWidth && x + 8 <= count; x += 8) {
            const uint8x16_t values = loadEight(source, x);
            const int16x8_t first = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(values))), second = vreinterpretq_s16_u16(vmovl_high_u8(values));
            const int16x8_t firstWeight = vld1q_s16(&axis.firstWeight[x]), secondWeight = vld1q_s16(&axis.secondWeight[x]);
            const int32x4_t low = vmlal_s16(vmull_s16(vget_low_s16(first), vget_low_s16(firstWeight)), vget_low_s16(second), vget_low_s16(secondWeight));
            const int32x4_t high = vmlal_high_s16(vmull_high_s16(first, firstWeight), second, secondWeight);
            vst1q_s16(output + x, vshrn_high_n_s32(vshrn_n_s32(low, 4), high, 4));
        }
#endif
        for(; x < count; ++x) {
            output[x] =
                int16_t(sameWidth ? source[x] << 7 : (source[axis.first[x]] * axis.firstWeight[x] + source[axis.second[x]] * axis.secondWeight[x]) >> 4);
        }
    }
};

inline void blendRows7Bit(const uint8_t* first, const uint8_t* second, int firstWeight, uint8_t* output, int count) {
    int x = 0;
#ifdef __aarch64__
    const uint8x16_t weightA = vdupq_n_u8(uint8_t(firstWeight)), weightB = vdupq_n_u8(uint8_t(128 - firstWeight));
    for(; x + 16 <= count; x += 16) {
        const uint8x16_t a = vld1q_u8(first + x), b = vld1q_u8(second + x);
        const uint16x8_t low = vmlal_u8(vmull_u8(vget_low_u8(a), vget_low_u8(weightA)), vget_low_u8(b), vget_low_u8(weightB));
        const uint16x8_t high = vmlal_high_u8(vmull_high_u8(a, weightA), b, weightB);
        vst1q_u8(output + x, vrshrn_high_n_u16(vrshrn_n_u16(low, 7), high, 7));
    }
#endif
    for(; x < count; ++x) output[x] = uint8_t((first[x] * firstWeight + second[x] * (128 - firstWeight) + 64) >> 7);
}

inline void blendRows11Bit(const int16_t* first, const int16_t* second, int firstWeight, int secondWeight, uint8_t* output, int count) {
    int x = 0;
#ifdef __aarch64__
    const int16x8_t weightA = vdupq_n_s16(int16_t(firstWeight)), weightB = vdupq_n_s16(int16_t(secondWeight));
    const auto eight = [&](int i) {
        const int16x8_t a = vshrq_n_s16(vqdmulhq_s16(vld1q_s16(first + i), weightA), 1);  // The upper 16 bits of the product
        const int16x8_t b = vshrq_n_s16(vqdmulhq_s16(vld1q_s16(second + i), weightB), 1);
        return vqrshrun_n_s16(vaddq_s16(a, b), 2);
    };
    for(; x + 16 <= count; x += 16) vst1q_u8(output + x, vcombine_u8(eight(x), eight(x + 8)));
#endif
    for(; x < count; ++x) output[x] = uint8_t(std::clamp((((first[x] * firstWeight) >> 16) + ((second[x] * secondWeight) >> 16) + 2) >> 2, 0, 255));
}

template <int CHANNELS>  // OpenCV rounds .5 up for one channel and to even for two
void halveRow(const uint8_t* upper, const uint8_t* lower, uint8_t* output, int count) {
    int x = 0;
#ifdef __aarch64__
    const auto eight = [&](int i) {
        const uint8x16_t a = vld1q_u8(upper + 2 * i), b = vld1q_u8(lower + 2 * i);
        if constexpr(CHANNELS == 1) return vrshrn_n_u16(vpadalq_u8(vpaddlq_u8(a), b), 2);
        const uint8x16_t order = {0, 2, 1, 3, 4, 6, 5, 7, 8, 10, 9, 11, 12, 14, 13, 15};  // Puts the values of one channel next to each other
        const uint16x8_t sum = vpadalq_u8(vpaddlq_u8(vqtbl1q_u8(a, order)), vqtbl1q_u8(b, order));
        return vshrn_n_u16(vaddq_u16(vaddq_u16(sum, vdupq_n_u16(1)), vandq_u16(vshrq_n_u16(sum, 2), vdupq_n_u16(1))), 2);
    };
    for(; x + 8 <= count; x += 8) vst1_u8(output + x, eight(x));
#endif
    for(; x < count; ++x) {
        const int i = 2 * x - x % CHANNELS;
        const int sum = upper[i] + upper[i + CHANNELS] + lower[i] + lower[i + CHANNELS];
        output[x] = uint8_t((sum + (CHANNELS == 1 ? 2 : 1 + ((sum >> 2) & 1))) >> 2);
    }
}

inline bool resizeLinear(const cv::Mat& source, cv::Mat& output) {  // Same bytes as cv::resize. False, without output: not supported
    const int channels = source.channels(), count = output.cols * channels;
    if(source.depth() != CV_8U || channels > 2) return false;

    if(source.cols == 2 * output.cols && source.rows == 2 * output.rows) {
        const auto halve = channels == 1 ? halveRow<1> : halveRow<2>;
        for(int y = 0; y < output.rows; ++y) halve(source.ptr(2 * y), source.ptr(2 * y + 1), output.ptr(y), count);
        return true;
    }

    const ResizeWeights weights = resizeWeights(source, output);
    const bool sameWidth = source.cols == output.cols;
    const ResizeColumns columns(weights, source.cols, output.cols, channels);
    if(!columns.supported) return false;
    const ResizeAxis rows = makeResizeAxis(weights, source.rows, output.rows, false, 1);

    if(weights == ResizeWeights::CAROTENE_7_BIT) {
        std::vector<uint8_t> blended(source.cols);
        for(int y = 0; y < output.rows; ++y) {
            blendRows7Bit(source.ptr(rows.first[y]), source.ptr(rows.second[y]), rows.firstWeight[y], sameWidth ? output.ptr(y) : blended.data(), source.cols);
            if(!sameWidth) columns.blend7Bit(blended.data(), output.ptr(y));
        }
        return true;
    }

    std::vector<int16_t> first(count), second(count);
    int firstRow = -1, secondRow = -1;  // The source rows in the two buffers
    for(int y = 0; y < output.rows; ++y) {
        if(rows.first[y] == secondRow) {
            std::swap(first, second);
            std::swap(firstRow, secondRow);
        }
        if(rows.first[y] != firstRow) columns.blend11Bit(source.ptr(firstRow = rows.first[y]), first.data());
        if(rows.second[y] != secondRow) columns.blend11Bit(source.ptr(secondRow = rows.second[y]), second.data());
        blendRows11Bit(first.data(), second.data(), rows.firstWeight[y], rows.secondWeight[y], output.ptr(y), count);
    }
    return true;
}

}  // namespace gate
}  // namespace dai
