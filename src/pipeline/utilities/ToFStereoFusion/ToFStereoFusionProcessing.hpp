#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <opencv2/core.hpp>
#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace dai {
namespace detail {

/**
 * What the fusion networks of all sizes share: the layout of their tensors.
 */
struct ToFStereoFusionNetwork {
    static constexpr int kCell = 4;
    static constexpr int kGeometryChannels = 6;
    static constexpr int kHistogramBins = 48;
    static constexpr int kHeadChannels = 9;
    static constexpr uint8_t kNeutralLikelihood = 128;  // 0.0 in the encoding of tof_lik4

    struct NetworkInputs {
        uint16_t* disparity;  // tof_d4
        uint8_t* geometry;    // tof_gs4
        uint8_t* confidence;  // tof_cs4
        uint8_t* histogram;   // tof_lh4
    };

    struct QuantizedTensor {
        const uint16_t* data;
        float scale;
        float zeroPoint;
        float operator()(size_t index) const {
            return (static_cast<float>(data[index]) - zeroPoint) * scale;
        }
    };

    struct NetworkOutputs {
        QuantizedTensor disparity;   // disp_low
        QuantizedTensor head;        // head9
        QuantizedTensor confidence;  // conf
    };

    static uint8_t confidenceThresholdToU8(float threshold) {
        constexpr float kDefault = 112.0f;
        const float clamped = std::clamp(threshold, 0.0f, 1.0f);
        const float value = clamped <= 0.5f ? clamped * 2.0f * kDefault : kDefault + (clamped - 0.5f) * 2.0f * (255.0f - kDefault);
        return static_cast<uint8_t>(std::lround(value));
    }
};

/**
 * Packs the ToF inputs of the fusion network and composes the fused depth from its outputs.
 * The stereo images and the fused depth are Width x Height. The ToF depth and confidence are aligned to the rectified left image at half of that size.
 */
template <int Width, int Height>
class ToFStereoFusionProcessorOf : public ToFStereoFusionNetwork {
    static_assert(Width > 0 && Height > 0 && Width % 16 == 0 && Height % 16 == 0, "The network size must be a multiple of 16: two blocks of ToF pixels");

   public:
    static constexpr int kWidth = Width, kHeight = Height;
    static constexpr int kLowWidth = kWidth / kCell, kLowHeight = kHeight / kCell;
    static constexpr int kHalfWidth = kWidth / 2, kHalfHeight = kHeight / 2;
    static constexpr int kToFWidth = kHalfWidth, kToFHeight = kHalfHeight;  // Aligned ToF depth and confidence

    ToFStereoFusionProcessorOf() {
        for(int raw = 0; raw < 256; ++raw) {
            const float linear = static_cast<float>(raw) / 255.0f;
            pixelWeight[raw] = std::max(linear * linear, 1e-4f);
        }
        fillBilinear(kWidth, kLowWidth, lowColumns);
        fillBilinear(kWidth, kHalfWidth, halfColumns);
        fillBilinear(kHalfWidth, kLowWidth, lowColumnsOfHalf);
    }

    void setFocalBaseline(float value) {  // Focal length in pixels of the Width x Height image times baseline in millimeters
        if(value == focalBaseline) return;
        focalBaseline = value;
        disparityOfDepth.assign(65536, 0.0f);
        for(size_t depth = kMinToFDepthMm; depth < disparityOfDepth.size(); ++depth) {
            disparityOfDepth[depth] = std::min(value / static_cast<float>(depth), kMaxToFDisparity);
        }
    }

    /// Takes the ToF depth in millimeters and its linear confidence, both kToFWidth x kToFHeight
    template <typename Executor>
    void pack(const cv::Mat& depth, const cv::Mat& confidence, const NetworkInputs& inputs, Executor& executor) {
        CV_Assert(depth.type() == CV_16UC1 && confidence.type() == CV_8UC1 && depth.size() == cv::Size(kToFWidth, kToFHeight)
                  && confidence.size() == depth.size());
        valid.create(depth.size(), CV_8UC1);
        cellSum.resize(static_cast<size_t>(kLowWidth) * kLowHeight);
        cellCount.resize(cellSum.size());
        tofDisparity.resize(static_cast<size_t>(kToFWidth) * kToFHeight);
        if(inputs.histogram != clearedHistogram || histogramBin.size() != cellSum.size()) {  // A buffer that this processor has not written yet
            std::memset(inputs.histogram, 0, cellSum.size() * kHistogramBins);
            histogramBin.assign(cellSum.size(), kNoHistogramBin);
            clearedHistogram = inputs.histogram;
        }
        executor(
            cv::Range(0, kLowHeight),
            [&](const cv::Range& rows) {
                for(int row = rows.start; row < rows.end; ++row) packRow(row, depth, confidence, inputs);
            },
            kStripes);
        fillBlocks();
        cv::dilate(valid, support, cv::Mat::ones(kSupportSize, kSupportSize, CV_8UC1), cv::Point(-1, -1), 1, cv::BORDER_CONSTANT, cv::Scalar(0));
        executor(
            cv::Range(0, kToFHeight),
            [&](const cv::Range& rows) {
                for(int row = rows.start; row < rows.end; ++row) denseRow(row);
            },
            kStripes);
    }

    /// Uses the ToF data of the last pack() call. An empty fusedConfidence gives the depth only
    template <typename Executor>
    void compose(
        const NetworkOutputs& outputs, uint8_t confidenceThreshold, const cv::Rect& region, cv::Mat& fusedDepth, cv::Mat& fusedConfidence, Executor& executor) {
        const bool writeConfidence = !fusedConfidence.empty();
        CV_Assert(fusedDepth.type() == CV_16UC1 && fusedDepth.size() == region.size());
        CV_Assert(!writeConfidence || (fusedConfidence.type() == CV_8UC1 && fusedConfidence.size() == region.size()));
        CV_Assert(!region.empty() && (region & cv::Rect(0, 0, kWidth, kHeight)) == region);
        CV_Assert(tofDisparity.size() == static_cast<size_t>(kToFWidth) * kToFHeight);
        updateToFWeight(outputs.head);
        correction.resize(tofDisparity.size());
        const int firstHalfRow = bilinear(region.y, kHeight, kHalfHeight).first;
        const int lastHalfRow = bilinear(region.y + region.height - 1, kHeight, kHalfHeight).second;
        executor(
            cv::Range(firstHalfRow, lastHalfRow + 1),
            [&](const cv::Range& rows) {
                for(int row = rows.start; row < rows.end; ++row) correctionRow(row, outputs);
            },
            kStripes);
        executor(
            cv::Range(0, region.height),
            [&](const cv::Range& rows) {
                for(int row = rows.start; row < rows.end; ++row) {
                    composeRow(region.y + row,
                               region,
                               outputs,
                               confidenceThreshold,
                               fusedDepth.ptr<uint16_t>(row),
                               writeConfidence ? fusedConfidence.ptr<uint8_t>(row) : nullptr);
                }
            },
            kStripes);
    }

   private:
    static constexpr size_t kMinToFDepthMm = 300;
    static constexpr float kMaxToFDisparity = 188.0f;
    static constexpr float kDisparityScale = 256.0f / 65535.0f;
    static constexpr float kHistogramStep = 4.0f;
    static constexpr float kMaxResidual = 4.0f;
    static constexpr int kToFWeightChannels = 4;  // The first head channels: one weight of the ToF disparity for each subpixel
    static constexpr int kResidualChannel = 5;
    static constexpr int kPackCell = 2;     // ToF pixels in a cell of the network inputs, in each direction
    static constexpr int kBlock4 = 4;       // ToF pixels in a block of the disparity that fills holes, in each direction
    static constexpr int kSupportSize = 5;  // In ToF pixels
    static constexpr int kFillPasses = 2;
    static constexpr int kBlocksWidth = kToFWidth / kBlock4, kBlocksHeight = kToFHeight / kBlock4;
    static constexpr double kStripes = 16.0;
    static constexpr uint8_t kNoHistogramBin = 255;

    struct Bilinear {
        int first, second;
        float weight;
    };

    static Bilinear bilinear(int index, int size, int sourceSize) {
        const float position = (static_cast<float>(index) + 0.5f) * static_cast<float>(sourceSize) / static_cast<float>(size) - 0.5f;
        const int first = static_cast<int>(std::floor(position));
        return {std::max(first, 0), std::min(first + 1, sourceSize - 1), position - static_cast<float>(first)};
    }

    static void fillBilinear(int size, int sourceSize, std::vector<Bilinear>& columns) {
        columns.resize(size);
        for(int i = 0; i < size; ++i) columns[i] = bilinear(i, size, sourceSize);
    }

    static uint8_t quantizeUnit(float value) {
        return static_cast<uint8_t>(std::lrintf(std::clamp(value, 0.0f, 1.0f) * 255.0f));
    }

    void packRow(int row, const cv::Mat& depth, const cv::Mat& confidence, const NetworkInputs& inputs) {
        for(int column = 0; column < kLowWidth; ++column) {
            float weightSum = 0.0f, weighted = 0.0f, weightedSquares = 0.0f, sum = 0.0f, confidenceSum = 0.0f;
            int validPixels = 0;
            for(int y = 0; y < kPackCell; ++y) {
                const auto* depthRow = depth.ptr<uint16_t>(row * kPackCell + y) + column * kPackCell;
                const auto* confidenceRow = confidence.ptr<uint8_t>(row * kPackCell + y) + column * kPackCell;
                auto* validRow = valid.ptr<uint8_t>(row * kPackCell + y) + column * kPackCell;
                for(int x = 0; x < kPackCell; ++x) {
                    const float disparity = disparityOfDepth[depthRow[x]];
                    tofDisparity[static_cast<size_t>(row * kPackCell + y) * kToFWidth + column * kPackCell + x] = disparity;  // For denseRow()
                    validRow[x] = disparity > 0.0f ? 1 : 0;
                    if(!validRow[x]) continue;
                    const float weight = pixelWeight[confidenceRow[x]];
                    weightSum += weight;
                    weighted += disparity * weight;
                    weightedSquares += disparity * disparity * weight;
                    sum += disparity;
                    confidenceSum += static_cast<float>(confidenceRow[x]);
                    ++validPixels;
                }
            }

            const size_t cell = static_cast<size_t>(row) * kLowWidth + column;
            auto* geometry = inputs.geometry + cell * kGeometryChannels;
            auto* histogram = inputs.histogram + cell * kHistogramBins;
            std::memset(geometry, 0, kGeometryChannels);
            if(const uint8_t last = histogramBin[cell]; last != kNoHistogramBin) {  // Only the two bins of the last frame are not 0
                histogram[last] = 0;
                if(last + 1 < kHistogramBins) histogram[last + 1] = 0;
                histogramBin[cell] = kNoHistogramBin;
            }
            cellSum[cell] = sum;
            cellCount[cell] = static_cast<uint8_t>(validPixels);
            if(validPixels == 0) {
                inputs.disparity[cell] = 0;
                inputs.confidence[cell] = 0;
                continue;
            }

            const float disparity = weighted / weightSum;
            const float coverage = static_cast<float>(validPixels) / static_cast<float>(kPackCell * kPackCell);
            const float gate = std::min(static_cast<float>(validPixels) * 0.5f, 1.0f);
            const float cellConfidence = confidenceSum / (255.0f * static_cast<float>(validPixels));  // The network takes the linear confidence

            inputs.disparity[cell] = static_cast<uint16_t>(std::lrintf(disparity / kDisparityScale));
            geometry[0] = quantizeUnit(gate);
            geometry[1] = quantizeUnit((weightedSquares / weightSum - disparity * disparity) / 64.0f);
            geometry[2] = quantizeUnit(coverage);
            inputs.confidence[cell] = quantizeUnit(cellConfidence);

            const float position = disparity / kHistogramStep;
            const int bin = std::min(static_cast<int>(position), kHistogramBins - 1);  // The maximum disparity is at the last bin
            const float fraction = std::min(position - static_cast<float>(bin), 1.0f);
            const float mass = gate * cellConfidence;
            histogram[bin] = quantizeUnit((1.0f - fraction) * mass);
            histogramBin[cell] = static_cast<uint8_t>(bin);
            if(bin + 1 < kHistogramBins) histogram[bin + 1] = quantizeUnit(fraction * mass);
        }
    }

    /// Mean disparity of each block of ToF pixels. Blocks without ToF depth get the mean of their neighbors
    void fillBlocks() {
        constexpr int kCellsInBlock = kBlock4 / kPackCell;
        blocks.resize(static_cast<size_t>(kBlocksWidth) * kBlocksHeight);
        for(int y = 0; y < kBlocksHeight; ++y) {
            for(int x = 0; x < kBlocksWidth; ++x) {
                float sum = 0.0f;
                int count = 0;
                for(int yy = 0; yy < kCellsInBlock; ++yy) {
                    for(int xx = 0; xx < kCellsInBlock; ++xx) {
                        const size_t cell = static_cast<size_t>(y * kCellsInBlock + yy) * kLowWidth + x * kCellsInBlock + xx;
                        sum += cellSum[cell];
                        count += cellCount[cell];
                    }
                }
                blocks[static_cast<size_t>(y) * kBlocksWidth + x] = count > 0 ? sum / static_cast<float>(count) : 0.0f;
            }
        }
        for(int pass = 0; pass < kFillPasses; ++pass) {
            previousBlocks = blocks;
            for(int y = 0; y < kBlocksHeight; ++y) {
                for(int x = 0; x < kBlocksWidth; ++x) {
                    auto& target = blocks[static_cast<size_t>(y) * kBlocksWidth + x];
                    if(target > 0.0f) continue;
                    float sum = 0.0f;
                    int count = 0;
                    for(int yy = std::max(y - 1, 0); yy <= std::min(y + 1, kBlocksHeight - 1); ++yy) {
                        for(int xx = std::max(x - 1, 0); xx <= std::min(x + 1, kBlocksWidth - 1); ++xx) {
                            const float value = previousBlocks[static_cast<size_t>(yy) * kBlocksWidth + xx];
                            sum += value;
                            count += value > 0.0f ? 1 : 0;
                        }
                    }
                    if(count > 0) target = sum / static_cast<float>(count);
                }
            }
        }
    }

    /// ToF disparity of each ToF pixel near a pixel with ToF depth: its own, or the one of its block. 0 for the other pixels
    void denseRow(int row) {
        const auto* supportRow = support.ptr<uint8_t>(row);
        const auto* blockRow = blocks.data() + static_cast<size_t>(row / kBlock4) * kBlocksWidth;
        auto* target = tofDisparity.data() + static_cast<size_t>(row) * kToFWidth;
        for(int x = 0; x < kToFWidth; ++x) {
            if(supportRow[x] != 0 && target[x] <= 0.0f) target[x] = blockRow[x / kBlock4];  // packRow() wrote the measured disparity, 0 for none
        }
    }

    void updateToFWeight(const QuantizedTensor& head) {
        if(tofWeight.size() == 65536 && head.scale == tofWeightScale && head.zeroPoint == tofWeightZeroPoint) return;
        tofWeight.resize(65536);
        for(size_t value = 0; value < tofWeight.size(); ++value) {  // The weight of a ToF pixel is the mean of the weights of its subpixels
            tofWeight[value] = 1.0f / (static_cast<float>(kToFWeightChannels) * (1.0f + std::exp(-(static_cast<float>(value) - head.zeroPoint) * head.scale)));
        }
        tofWeightScale = head.scale;
        tofWeightZeroPoint = head.zeroPoint;
    }

    template <int SourceWidth>
    using PaddedRow = std::array<float, SourceWidth + 2>;  // Value x is at index x + 1. The first and the last value are repeated

    template <int SourceWidth, typename Source>
    static PaddedRow<SourceWidth> interpolateRows(const Source& source, const Bilinear& rows) {
        PaddedRow<SourceWidth> result;
        const size_t first = static_cast<size_t>(rows.first) * SourceWidth, second = static_cast<size_t>(rows.second) * SourceWidth;
        for(int x = 0; x < SourceWidth; ++x) {
            const float value = source(first + x);
            result[x + 1] = value + (source(second + x) - value) * rows.weight;
        }
        result.front() = result[1];
        result.back() = result[SourceWidth];
        return result;
    }

    /// What the ToF disparity adds to the disparity of the network, for each ToF pixel of a row
    void correctionRow(int row, const NetworkOutputs& outputs) {
        const auto disparity = interpolateRows<kLowWidth>(outputs.disparity, bilinear(row, kHalfHeight, kLowHeight));
        const auto* tofRow = tofDisparity.data() + static_cast<size_t>(row) * kToFWidth;
        const auto* head = outputs.head.data + static_cast<size_t>(row) * kHalfWidth * kHeadChannels;
        auto* target = correction.data() + static_cast<size_t>(row) * kHalfWidth;
        for(int x = 0; x < kHalfWidth; ++x, head += kHeadChannels) {
            if(tofRow[x] <= 0.0f) {
                target[x] = 0.0f;
                continue;
            }
            float weight = 0.0f;
            for(int channel = 0; channel < kToFWeightChannels; ++channel) weight += tofWeight[head[channel]];
            const auto& low = lowColumnsOfHalf[x];
            const float lowFirst = disparity[low.first + 1], lowSecond = disparity[low.second + 1];
            target[x] = weight * (tofRow[x] - (lowFirst + (lowSecond - lowFirst) * low.weight));
        }
    }

    struct ComposeSources {
        PaddedRow<kLowWidth> disparity;
        PaddedRow<kHalfWidth> correction;
        PaddedRow<kHalfWidth> confidence;
        const uint16_t* residual;  // First of the two head channels of this row
        float residualScale, residualZeroPoint;
        float minDisparity;
        uint8_t confidenceThreshold;
        bool hasConfidence;  // False: nothing uses the confidence, and all pixels count as confident
    };

    /// A null fusedConfidence writes the depth only
    void composeRow(
        int y, const cv::Rect& region, const NetworkOutputs& outputs, uint8_t confidenceThreshold, uint16_t* fusedDepth, uint8_t* fusedConfidence) const {
        const bool hasConfidence = fusedConfidence != nullptr || confidenceThreshold > 0;
        const auto halfRows = bilinear(y, kHeight, kHalfHeight);
        const auto correctionAt = [this](size_t index) { return correction[index]; };
        const auto* residual = outputs.head.data + static_cast<size_t>(y / 2) * kHalfWidth * kHeadChannels + static_cast<size_t>(y & 1) * 2 + kResidualChannel;
        const ComposeSources sources{interpolateRows<kLowWidth>(outputs.disparity, bilinear(y, kHeight, kLowHeight)),
                                     interpolateRows<kHalfWidth>(correctionAt, halfRows),
                                     hasConfidence ? interpolateRows<kHalfWidth>(outputs.confidence, halfRows) : PaddedRow<kHalfWidth>{},
                                     residual,
                                     outputs.head.scale,
                                     outputs.head.zeroPoint,
                                     focalBaseline / 65535.0f,
                                     confidenceThreshold,
                                     hasConfidence};

        const int end = region.x + region.width;
        int x = region.x;
        const auto confidenceAt = [&](int column) { return fusedConfidence != nullptr ? fusedConfidence + (column - region.x) : nullptr; };
#if CV_SIMD128
        const int blocksStart = std::min((region.x + kBlock - 1) / kBlock * kBlock, end);
        for(; x < blocksStart; ++x) composePixel(sources, x, fusedDepth[x - region.x], confidenceAt(x));
        for(; x + kBlock <= end; x += kBlock) composeBlock(sources, x, fusedDepth + (x - region.x), confidenceAt(x));
#endif
        for(; x < end; ++x) composePixel(sources, x, fusedDepth[x - region.x], confidenceAt(x));
    }

    void composePixel(const ComposeSources& sources, int x, uint16_t& fusedDepth, uint8_t* fusedConfidence) const {
        const auto interpolate = [](const auto& row, const Bilinear& column) {
            const float first = row[column.first + 1], second = row[column.second + 1];
            return first + (second - first) * column.weight;
        };
        const size_t head = static_cast<size_t>(x / 2) * kHeadChannels + (x & 1);
        const float residual = (static_cast<float>(sources.residual[head]) - sources.residualZeroPoint) * sources.residualScale;
        const float disparity =
            interpolate(sources.disparity, lowColumns[x]) + std::clamp(residual, -kMaxResidual, kMaxResidual) + interpolate(sources.correction, halfColumns[x]);
        const float confidence = sources.hasConfidence ? interpolate(sources.confidence, halfColumns[x]) : 1.0f;
        const uint16_t depthMm = disparity >= sources.minDisparity ? static_cast<uint16_t>(std::min(focalBaseline / disparity + 0.5f, 65535.0f)) : 0;
        const uint8_t confidenceU8 = depthMm != 0 ? quantizeUnit(confidence) : 0;
        if(fusedConfidence != nullptr) *fusedConfidence = confidenceU8;
        fusedDepth = confidenceU8 >= sources.confidenceThreshold ? depthMm : 0;
    }

#if CV_SIMD128
    static constexpr int kBlock = 8;  // Two cells of the low-resolution disparity

    struct ComposedHalf {
        cv::v_uint32x4 depth, confidence;
    };

    ComposedHalf composeHalfBlock(const ComposeSources& sources,
                                  const cv::v_float32x4& coarse,
                                  const cv::v_float32x4& correctionValues,
                                  const cv::v_float32x4& confidence,
                                  const cv::v_uint32x4& rawResidual) const {
        const auto zero = cv::v_setzero_f32();
        const auto baseline = cv::v_setall_f32(focalBaseline);

        const auto residual =
            (cv::v_cvt_f32(cv::v_reinterpret_as_s32(rawResidual)) - cv::v_setall_f32(sources.residualZeroPoint)) * cv::v_setall_f32(sources.residualScale);
        const auto disparity = coarse + cv::v_min(cv::v_max(residual, cv::v_setall_f32(-kMaxResidual)), cv::v_setall_f32(kMaxResidual)) + correctionValues;

        const auto hasDepth = cv::v_reinterpret_as_s32(disparity >= cv::v_setall_f32(sources.minDisparity));
        const auto depthMm = cv::v_trunc(cv::v_min(baseline / disparity + cv::v_setall_f32(0.5f), cv::v_setall_f32(65535.0f))) & hasDepth;
        const auto unit = cv::v_min(cv::v_max(confidence, zero), cv::v_setall_f32(1.0f));
        const auto confidenceU8 = cv::v_round(unit * cv::v_setall_f32(255.0f)) & (depthMm != cv::v_setzero_s32());
        return {cv::v_reinterpret_as_u32(depthMm), cv::v_reinterpret_as_u32(confidenceU8)};
    }

    void composeBlock(const ComposeSources& sources, int x, uint16_t* fusedDepth, uint8_t* fusedConfidence) const {
        std::array<uint16_t, kBlock> residuals;
        for(int pair = 0; pair < kBlock / 2; ++pair) {
            std::memcpy(residuals.data() + pair * 2, sources.residual + static_cast<size_t>(x / 2 + pair) * kHeadChannels, 2 * sizeof(uint16_t));
        }
        cv::v_uint32x4 residualLeft, residualRight;
        cv::v_expand(cv::v_load(residuals.data()), residualLeft, residualRight);

        const auto interpolate = [](const cv::v_float32x4& first, const cv::v_float32x4& second, const cv::v_float32x4& weight) {
            return first + (second - first) * weight;
        };
        const auto cells = cv::v_load(sources.disparity.data() + x / kCell);  // Cells -1, 0, 1 and 2 from the first cell of the block
        cv::v_float32x4 cellsLeft, cellsRight;
        cv::v_zip(cells, cells, cellsLeft, cellsRight);
        const auto cellsMiddle = cv::v_extract<2>(cellsLeft, cellsRight);
        const cv::v_float32x4 cellWeights(0.625f, 0.875f, 0.125f, 0.375f);

        const auto interpolateHalf = [&](const PaddedRow<kHalfWidth>& row, int half) {
            const auto values = cv::v_load(row.data() + half);  // Half-resolution pixels -1, 0, 1 and 2 from the given one
            cv::v_float32x4 left, right;
            cv::v_zip(values, values, left, right);
            return interpolate(cv::v_extract<1>(left, right), cv::v_extract<3>(left, right), cv::v_float32x4(0.75f, 0.25f, 0.75f, 0.25f));
        };
        const auto confidenceOf = [&](int half) { return sources.hasConfidence ? interpolateHalf(sources.confidence, half) : cv::v_setall_f32(1.0f); };

        const int half = x / 2;
        const auto left = composeHalfBlock(
            sources, interpolate(cellsLeft, cellsMiddle, cellWeights), interpolateHalf(sources.correction, half), confidenceOf(half), residualLeft);
        const auto right = composeHalfBlock(
            sources, interpolate(cellsMiddle, cellsRight, cellWeights), interpolateHalf(sources.correction, half + 2), confidenceOf(half + 2), residualRight);
        const auto confidence = cv::v_pack(left.confidence, right.confidence);
        const auto isConfident = confidence >= cv::v_setall_u16(sources.confidenceThreshold);
        cv::v_store(fusedDepth, cv::v_pack(left.depth, right.depth) & isConfident);
        if(fusedConfidence != nullptr) cv::v_pack_store(fusedConfidence, confidence);
    }
#endif

    float focalBaseline = 0.0f;
    std::vector<float> disparityOfDepth;  // 0 for depth that the network must not use
    std::array<float, 256> pixelWeight{};
    std::vector<Bilinear> lowColumns, halfColumns, lowColumnsOfHalf;
    cv::Mat valid, support;                     // ToF pixels with depth, and the ones near them
    std::vector<float> cellSum;                 // Sum of the ToF disparities of each cell of the network inputs
    std::vector<uint8_t> cellCount;             // ToF pixels with depth in each cell
    std::vector<uint8_t> histogramBin;          // First histogram bin that the last pack() set in each cell, or kNoHistogramBin
    const uint8_t* clearedHistogram = nullptr;  // Histogram buffer that histogramBin describes
    std::vector<float> blocks, previousBlocks;
    std::vector<float> tofDisparity;  // For each ToF pixel, from pack()
    std::vector<float> correction;    // For each ToF pixel, from compose()
    std::vector<float> tofWeight;     // Of each head value
    float tofWeightScale = 0.0f, tofWeightZeroPoint = 0.0f;
};

using ToFStereoFusionProcessor = ToFStereoFusionProcessorOf<1280, 800>;

}  // namespace detail
}  // namespace dai
