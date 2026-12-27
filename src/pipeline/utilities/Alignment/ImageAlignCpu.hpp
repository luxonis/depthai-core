#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <utility>
#include <vector>

#include "depthai/utility/ImageAlignDepth.hpp"

namespace dai::detail {

inline void remapGrayF16(const cv::Mat& input, cv::Mat& output, const cv::Mat& mapX, const cv::Mat& mapY, int interpolation = cv::INTER_NEAREST) {
    if(interpolation == cv::INTER_NEAREST) {
        constexpr uint16_t kNan = 0xFFFF;
        cv::Mat input16(input.rows, input.cols, CV_16UC1, input.data, input.step[0]);
        cv::Mat output16(output.rows, output.cols, CV_16UC1, output.data, output.step[0]);
        cv::remap(input16, output16, mapX, mapY, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(kNan));
        return;
    }
    cv::Mat input32, output32;
    cv::Mat(input.rows, input.cols, CV_16FC1, input.data, input.step[0]).convertTo(input32, CV_32F);
    cv::remap(input32, output32, mapX, mapY, interpolation, cv::BORDER_CONSTANT, cv::Scalar(std::numeric_limits<float>::quiet_NaN()));
    cv::Mat output16f(output.rows, output.cols, CV_16FC1, output.data, output.step[0]);
    output32.convertTo(output16f, CV_16F);
}

inline std::vector<std::ptrdiff_t> nearestDepthOffsets(const cv::Mat& mapX, const cv::Mat& mapY, cv::Size sourceSize, size_t sourceStride) {
    CV_Assert(mapX.type() == CV_32FC1 && mapY.type() == CV_32FC1 && mapX.size() == mapY.size());
    std::vector<std::ptrdiff_t> offsets(mapX.total(), -1);  // -1 marks the constant-zero border.
    for(int y = 0; y < mapX.rows; ++y) {
        for(int x = 0; x < mapX.cols; ++x) {
            const float u = mapX.at<float>(y, x), v = mapY.at<float>(y, x);
            if(!std::isfinite(u) || !std::isfinite(v) || u < -1 || v < -1 || u > sourceSize.width || v > sourceSize.height) continue;
            const int col = cvRound(u), row = cvRound(v);
            if(col >= 0 && row >= 0 && col < sourceSize.width && row < sourceSize.height) offsets[y * mapX.cols + x] = row * sourceStride + col;
        }
    }
    return offsets;
}

struct ImageAlignCpuParallelFor {
    template <typename Body>
    void operator()(const cv::Range& range, const Body& body, double stripes) const {
        cv::parallel_for_(range, body, stripes);
    }
};

template <typename Gpu, typename GpuRun, typename CpuRun, typename OnError>
inline bool runGpuWithCpuFallback(std::unique_ptr<Gpu>& gpu, GpuRun&& runGpu, CpuRun&& runCpu, OnError&& onError) {
    if(gpu) {
        try {
            runGpu(*gpu);
            return true;
        } catch(const std::exception& error) {
            gpu.reset();  // Release first, so a throwing onError cannot leave the failed GPU in use.
            onError(error);
        }
    }
    runCpu();
    return false;
}

inline constexpr size_t kDepthShiftLutSize = 65536;
inline constexpr int kNoShiftSource = -1;

template <typename DepthLut>
inline void fillDepthShiftLut(DepthLut& lut, float shift) {
    CV_Assert(std::size(lut) == kDepthShiftLutSize);
    lut[0] = 0.0f;
    for(size_t depth = 1; depth < kDepthShiftLutSize; ++depth) lut[depth] = shift / static_cast<float>(depth);
}

struct DepthAlignTables {
    std::vector<float> rectifiedRayZ;       // Source Z per unit rectified depth, for each rectified pixel
    std::vector<float> alignedDepthScales;  // Target Z scale for each aligned pixel
    float alignedDepthOffset = 0.0f;        // (R^T T).z
};

inline DepthAlignTables depthAlignTables(
    const cv::Mat& R1, const cv::Mat& rectifiedK, cv::Size rectifiedSize, const cv::Mat& R, const cv::Mat& alignK, const cv::Mat& T, cv::Size alignSize) {
    const cv::Mat sourceZFromRectifiedPixel = R1.t() * rectifiedK.inv();
    const cv::Mat sourceZFromAlignedPixel = R.t() * alignK.inv();
    const cv::Mat sourceTranslation = R.t() * T.t();
    const auto row2 = [](const cv::Mat& m) { return std::array<float, 3>{m.at<float>(2, 0), m.at<float>(2, 1), m.at<float>(2, 2)}; };
    DepthAlignTables tables;
    tables.rectifiedRayZ = impl::imageAlignRayZ(rectifiedSize.width, rectifiedSize.height, row2(sourceZFromRectifiedPixel));
    tables.alignedDepthScales = impl::imageAlignDepthScales(alignSize.width, alignSize.height, row2(sourceZFromAlignedPixel));
    tables.alignedDepthOffset = sourceTranslation.at<float>(2);
    return tables;
}

template <typename DepthLut, typename ParallelFor = ImageAlignCpuParallelFor>
inline void remapAndShiftDepth(const cv::Mat& input,
                               cv::Mat& output,
                               cv::Size rectifiedSize,
                               const std::vector<std::ptrdiff_t>& offsets,
                               const DepthLut& depthLut,
                               bool shiftPositive,
                               const std::vector<float>& rectifiedRayZ,
                               ParallelFor&& parallelFor = ParallelFor{},
                               cv::Mat* shiftSources = nullptr) {  // CV_32SC1: the rectified pixel index each shifted pixel came from
    CV_Assert(std::size(depthLut) == kDepthShiftLutSize);          // 256 KB: callers keep it off small thread stacks (512 KB on macOS).
    CV_Assert(input.type() == CV_16UC1 && offsets.size() == static_cast<size_t>(rectifiedSize.area()) && rectifiedRayZ.size() == offsets.size());
    output.create(rectifiedSize, CV_16UC1);
    if(shiftSources) shiftSources->create(rectifiedSize, CV_32SC1);
    const int width = output.cols;
    const auto* source = input.ptr<uint16_t>();
    parallelFor(
        cv::Range(0, output.rows),
        [&](const cv::Range& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = output.ptr<uint16_t>(y);
                const auto* map = offsets.data() + static_cast<size_t>(y) * width;
                const auto* rays = rectifiedRayZ.data() + static_cast<size_t>(y) * width;
                std::fill_n(aligned, width, 0);
                auto* sources = shiftSources ? shiftSources->ptr<int>(y) : nullptr;
                if(sources) std::fill_n(sources, width, kNoShiftSource);
                const auto write = [&](int target, int from, uint16_t depth) {
                    aligned[target] = depth;
                    if(sources) sources[target] = y * width + from;
                };
                for(int x = shiftPositive ? width - 1 : 0; x >= 0 && x < width; x += shiftPositive ? -1 : 1) {
                    if(map[x] < 0) continue;
                    const uint16_t depth = source[map[x]];
                    if(depth == 0 || rays[x] == 0.0f) continue;
                    const float projectedX = x + depthLut[depth] * rays[x];
                    if(!(projectedX > -1.5f && projectedX < width + 0.5f)) continue;
                    const int u = projectedX >= 0.5f ? static_cast<int>(projectedX + 0.5f) : (projectedX <= -0.5f ? -1 : 0);
                    if(u == x) {
                        write(x, x, depth);
                        continue;
                    }
                    for(const int target : {u, u + (shiftPositive ? 1 : -1)}) {
                        if(target >= 0 && target < width) write(target, x, depth);
                    }
                }
            }
        },
        std::max(1.0, static_cast<double>(width) * output.rows / 16384.0));
}

template <typename ParallelFor = ImageAlignCpuParallelFor>
inline void remapAndConvertDepth(const cv::Mat& input,
                                 cv::Mat& output,
                                 const std::vector<std::ptrdiff_t>& offsets,
                                 const std::vector<float>& scales,
                                 float offset,
                                 ParallelFor&& parallelFor = ParallelFor{}) {
    CV_Assert(input.type() == CV_16UC1 && output.type() == CV_16UC1 && offsets.size() == output.total() && scales.size() == offsets.size());
    const auto* source = input.ptr<uint16_t>();
    parallelFor(
        cv::Range(0, output.rows),
        [&](const cv::Range& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* target = output.ptr<uint16_t>(y);
                const size_t start = static_cast<size_t>(y) * output.cols;
                for(int x = 0; x < output.cols; ++x) {
                    const auto index = offsets[start + x];
                    target[x] = index < 0 ? 0 : impl::imageAlignScaleDepth(source[index], scales[start + x], offset);
                }
            }
        },
        std::max(1.0, static_cast<double>(output.cols) * output.rows / 16384.0));
}

inline std::vector<int32_t> restrideOffsets(const std::vector<std::ptrdiff_t>& offsets, std::ptrdiff_t stride, std::ptrdiff_t newStride) {
    std::vector<int32_t> restrided(offsets.size());
    for(size_t i = 0; i < offsets.size(); ++i) {
        const auto offset = offsets[i];
        restrided[i] = offset < 0 ? -1 : static_cast<int32_t>(stride == newStride ? offset : offset / stride * newStride + offset % stride);
    }
    return restrided;
}

struct ShiftedSourceMaps {
    const std::vector<std::ptrdiff_t>& alignedOffsets;
    const cv::Mat& shiftSources;
    const std::vector<int32_t>& rectifiedFrameOffsets;

    struct Lookup {
        const std::ptrdiff_t* alignedOffsets;
        const int* shiftSources;
        const int32_t* rectifiedFrameOffsets;

        int32_t operator()(size_t alignedIndex) const {
            const auto shifted = alignedOffsets[alignedIndex];
            const auto rectified = shifted < 0 ? kNoShiftSource : shiftSources[shifted];
            return rectified < 0 ? -1 : rectifiedFrameOffsets[rectified];
        }
    };

    Lookup lookup(size_t alignedPixels) const {
        CV_Assert(shiftSources.type() == CV_32SC1 && shiftSources.isContinuous());
        CV_Assert(alignedOffsets.size() == alignedPixels && rectifiedFrameOffsets.size() == shiftSources.total());
        return {alignedOffsets.data(), shiftSources.ptr<int>(), rectifiedFrameOffsets.data()};
    }
};

template <typename ParallelFor = ImageAlignCpuParallelFor>
inline void composeSourceOffsets(const ShiftedSourceMaps& maps,
                                 cv::Size alignedSize,
                                 std::vector<int32_t>& offsets,
                                 ParallelFor&& parallelFor = ParallelFor{}) {
    const auto frameOffset = maps.lookup(static_cast<size_t>(alignedSize.area()));
    offsets.resize(maps.alignedOffsets.size());
    auto* composed = offsets.data();
    parallelFor(
        cv::Range(0, alignedSize.height),
        [&, frameOffset, composed](const cv::Range& rows) {
            const size_t end = static_cast<size_t>(rows.end) * alignedSize.width;
            for(size_t i = static_cast<size_t>(rows.start) * alignedSize.width; i < end; ++i) composed[i] = frameOffset(i);
        },
        std::max(1.0, static_cast<double>(alignedSize.area()) / 16384.0));
}

template <typename ParallelFor = ImageAlignCpuParallelFor>
inline void gatherPlaneThroughMaps(const uint8_t* source, cv::Mat& target, const ShiftedSourceMaps& maps, ParallelFor&& parallelFor = ParallelFor{}) {
    CV_Assert(target.type() == CV_8UC1);
    const auto frameOffset = maps.lookup(target.total());
    parallelFor(
        cv::Range(0, target.rows),
        [&, frameOffset](const cv::Range& rows) {
            const auto width = static_cast<size_t>(target.cols);
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = target.ptr<uint8_t>(y);
                const size_t row = static_cast<size_t>(y) * width;
                for(size_t x = 0; x < width; ++x) {
                    const auto offset = frameOffset(row + x);
                    aligned[x] = offset < 0 ? 0 : source[offset];
                }
            }
        },
        std::max(1.0, static_cast<double>(target.total()) / 16384.0));
}

template <typename Pixel, typename ParallelFor = ImageAlignCpuParallelFor>
inline void gatherPlane(const Pixel* source, cv::Mat& target, const std::vector<int32_t>& offsets, ParallelFor&& parallelFor = ParallelFor{}) {
    CV_Assert(target.type() == cv::traits::Type<Pixel>::value && offsets.size() == target.total());
    parallelFor(
        cv::Range(0, target.rows),
        [&](const cv::Range& rows) {
            const int width = target.cols;
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = target.ptr<Pixel>(y);
                const auto* map = offsets.data() + static_cast<size_t>(y) * width;
                for(int x = 0; x < width; ++x) aligned[x] = map[x] < 0 ? 0 : source[map[x]];
            }
        },
        std::max(1.0, static_cast<double>(target.total()) / 16384.0));
}

inline std::vector<int32_t> nearestOffsets(const cv::Mat& mapX, const cv::Mat& mapY, cv::Size sourceSize, size_t sourceStridePixels) {
    const auto stride = static_cast<std::ptrdiff_t>(sourceStridePixels);
    return restrideOffsets(nearestDepthOffsets(mapX, mapY, sourceSize, sourceStridePixels), stride, stride);
}

inline void gatherImage(const cv::Mat& source, cv::Mat& target, const std::vector<int32_t>& offsets) {
    CV_Assert(source.type() == target.type());
    source.depth() == CV_16U ? gatherPlane(source.ptr<uint16_t>(), target, offsets) : gatherPlane(source.ptr<uint8_t>(), target, offsets);
}

}  // namespace dai::detail
