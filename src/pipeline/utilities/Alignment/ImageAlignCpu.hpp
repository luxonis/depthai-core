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
#include <stdexcept>
#include <utility>
#include <vector>

#include "depthai/utility/ImageAlignDepth.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"
#include "pipeline/utilities/Alignment/StereoMatrices.hpp"

namespace dai::detail {

struct RowRange {
    RowRange() = default;
    RowRange(int first, int last) : start(first), end(last) {}
    int start = 0;
    int end = 0;
};

struct ImageAlignCpuParallelFor {
    static constexpr double kNsPerPixel = 8.0;
    int maxThreads = 0;

    template <typename Body>
    void operator()(const RowRange& range, const Body& body, double stripes) const {
        const int rows = range.end - range.start;
        if(rows <= 0) return;
        const int bands = std::max(1, std::min(rows, static_cast<int>(std::lround(stripes))));
        imgproc::parallelFor(bands, stripes * 16384.0 * kNsPerPixel, maxThreads, [&](int band) {
            body(RowRange(range.start + static_cast<int>(static_cast<std::int64_t>(rows) * band / bands),
                          range.start + static_cast<int>(static_cast<std::int64_t>(rows) * (band + 1) / bands)));
        });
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

inline constexpr size_t kDepthShiftLutSize = 65536;  // 256 KB: callers keep it off small thread stacks (512 KB on macOS).
inline constexpr int kNoShiftSource = -1;

template <typename DepthLut>
inline void fillDepthShiftLut(DepthLut& lut, float shift) {
    if(std::size(lut) != kDepthShiftLutSize) throw std::invalid_argument("fillDepthShiftLut: the table needs 65536 entries");
    lut[0] = 0.0f;
    for(size_t depth = 1; depth < kDepthShiftLutSize; ++depth) lut[depth] = shift / static_cast<float>(depth);
}

struct DepthAlignTables {
    std::vector<float> rectifiedRayZ;       // Source Z per unit rectified depth, for each rectified pixel
    std::vector<float> alignedDepthScales;  // Target Z scale for each aligned pixel
    float alignedDepthOffset = 0.0f;        // (R^T T).z
};

inline std::array<float, 3> transposedProductRow2(const Matrix3x3f& a, const Matrix3x3f& b) {
    std::array<float, 3> row{};
    for(size_t j = 0; j < 3; ++j) {
        double sum = 0.0;
        for(size_t k = 0; k < 3; ++k) sum += static_cast<double>(a[k][2]) * static_cast<double>(b[k][j]);
        row[j] = static_cast<float>(sum);
    }
    return row;
}

inline DepthAlignTables depthAlignTables(const Matrix3x3f& R1,
                                         const Matrix3x3f& rectifiedK,
                                         imgproc::Size rectifiedSize,
                                         const Matrix3x3f& R,
                                         const Matrix3x3f& alignK,
                                         const std::array<float, 3>& T,
                                         imgproc::Size alignSize) {
    Matrix3x3f rectifiedInverse{}, alignInverse{};
    imgproc::invert(rectifiedK, rectifiedInverse);
    imgproc::invert(alignK, alignInverse);
    double offset = 0.0;
    for(size_t k = 0; k < 3; ++k) offset += static_cast<double>(R[k][2]) * static_cast<double>(T[k]);
    DepthAlignTables tables;
    tables.rectifiedRayZ = impl::imageAlignRayZ(rectifiedSize.width, rectifiedSize.height, transposedProductRow2(R1, rectifiedInverse));
    tables.alignedDepthScales = impl::imageAlignDepthScales(alignSize.width, alignSize.height, transposedProductRow2(R, alignInverse));
    tables.alignedDepthOffset = static_cast<float>(offset);
    return tables;
}

inline void requireDepthViews(const imgproc::ConstImageView& input, const imgproc::ConstImageView& output, std::size_t offsets, std::size_t perPixel) {
    if(input.elem() != imgproc::Elem::U16 || input.channels() != 1 || output.elem() != imgproc::Elem::U16 || output.channels() != 1) {
        throw std::invalid_argument("ImageAlign: depth images must be U16 x 1");
    }
    const auto pixels = static_cast<std::size_t>(output.width()) * static_cast<std::size_t>(output.height());
    if(offsets != pixels || perPixel != pixels) throw std::invalid_argument("ImageAlign: the offsets and tables need one entry per output pixel");
}

template <typename Offset, typename DepthLut, typename ParallelFor = ImageAlignCpuParallelFor>
inline void remapAndShiftDepth(const imgproc::ConstImageView& input,
                               const imgproc::ImageView& output,
                               const Offset* offsets,
                               const DepthLut& depthLut,
                               bool shiftPositive,
                               const float* rectifiedRayZ,
                               ParallelFor&& parallelFor = ParallelFor{},
                               const imgproc::ImageView* shiftSources = nullptr) {  // S32 x 1: the rectified pixel index each shifted pixel came from
    if(std::size(depthLut) != kDepthShiftLutSize) throw std::invalid_argument("remapAndShiftDepth: the table needs 65536 entries");
    if(shiftSources != nullptr && (shiftSources->elem() != imgproc::Elem::S32 || shiftSources->size() != output.size())) {
        throw std::invalid_argument("remapAndShiftDepth: shiftSources must be S32 x 1 of the output size");
    }
    const int width = output.width();
    const auto* source = input.row<uint16_t>(0);
    parallelFor(
        RowRange(0, output.height()),
        [&](const auto& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = output.row<uint16_t>(y);
                const auto* map = offsets + static_cast<size_t>(y) * width;
                const auto* rays = rectifiedRayZ + static_cast<size_t>(y) * width;
                std::fill_n(aligned, width, 0);
                auto* sources = shiftSources ? shiftSources->row<int>(y) : nullptr;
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
        std::max(1.0, static_cast<double>(width) * output.height() / 16384.0));
}

template <typename Offset, typename ParallelFor = ImageAlignCpuParallelFor>
inline void remapAndConvertDepth(const imgproc::ConstImageView& input,
                                 const imgproc::ImageView& output,
                                 const Offset* offsets,
                                 const float* scales,
                                 float offset,
                                 ParallelFor&& parallelFor = ParallelFor{}) {
    const auto* source = input.row<uint16_t>(0);
    const int width = output.width();
    parallelFor(
        RowRange(0, output.height()),
        [&](const auto& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* target = output.row<uint16_t>(y);
                const size_t start = static_cast<size_t>(y) * width;
                for(int x = 0; x < width; ++x) {
                    const auto index = offsets[start + x];
                    target[x] = index < 0 ? 0 : impl::imageAlignScaleDepth(source[index], scales[start + x], offset);
                }
            }
        },
        std::max(1.0, static_cast<double>(width) * output.height() / 16384.0));
}

template <typename Offset>
inline std::vector<int32_t> restrideOffsets(const Offset* offsets, size_t count, std::ptrdiff_t stride, std::ptrdiff_t newStride) {
    std::vector<int32_t> restrided(count);
    for(size_t i = 0; i < count; ++i) {
        const std::ptrdiff_t offset = offsets[i];
        restrided[i] = offset < 0 ? -1 : static_cast<int32_t>(stride == newStride ? offset : offset / stride * newStride + offset % stride);
    }
    return restrided;
}

template <typename Offset>
struct ShiftedSourceLookup {
    const Offset* alignedOffsets;
    const int* shiftSources;
    const int32_t* rectifiedFrameOffsets;

    int32_t operator()(size_t alignedIndex) const {
        const auto shifted = alignedOffsets[alignedIndex];
        const auto rectified = shifted < 0 ? kNoShiftSource : shiftSources[shifted];
        return rectified < 0 ? -1 : rectifiedFrameOffsets[rectified];
    }
};

template <typename Offset, typename ParallelFor = ImageAlignCpuParallelFor>
inline void composeSourceOffsets(const ShiftedSourceLookup<Offset>& frameOffset,
                                 imgproc::Size alignedSize,
                                 std::vector<int32_t>& offsets,
                                 ParallelFor&& parallelFor = ParallelFor{}) {
    offsets.resize(static_cast<size_t>(alignedSize.width) * static_cast<size_t>(alignedSize.height));
    auto* composed = offsets.data();
    parallelFor(
        RowRange(0, alignedSize.height),
        [&, frameOffset, composed](const auto& rows) {
            const size_t end = static_cast<size_t>(rows.end) * alignedSize.width;
            for(size_t i = static_cast<size_t>(rows.start) * alignedSize.width; i < end; ++i) composed[i] = frameOffset(i);
        },
        std::max(1.0, static_cast<double>(alignedSize.width) * alignedSize.height / 16384.0));
}

template <typename Lookup, typename ParallelFor = ImageAlignCpuParallelFor>
inline void gatherPlane(const uint8_t* source, const imgproc::ImageView& target, const Lookup& offsetOf, ParallelFor&& parallelFor = ParallelFor{}) {
    if(target.elem() != imgproc::Elem::U8 || target.channels() != 1) throw std::invalid_argument("gatherPlane: the target must be U8 x 1");
    const auto width = static_cast<size_t>(target.width());
    parallelFor(
        RowRange(0, target.height()),
        [&](const auto& rows) {
            for(int y = rows.start; y < rows.end; ++y) {
                auto* aligned = target.row<uint8_t>(y);
                const size_t row = static_cast<size_t>(y) * width;
                for(size_t x = 0; x < width; ++x) {
                    const auto offset = offsetOf(row + x);
                    aligned[x] = offset < 0 ? 0 : source[offset];
                }
            }
        },
        std::max(1.0, static_cast<double>(target.width()) * target.height() / 16384.0));
}

}  // namespace dai::detail
