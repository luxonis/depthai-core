#pragma once

#include <opencv2/imgproc.hpp>
#include <utility>

#include "BilinearRemap.hpp"

namespace dai {
namespace detail {

class PlaneMaps {
    friend class FrameMaps;
#ifdef __aarch64__
    static constexpr double kPixelsPerThread = 4e6;  // Below 4K a second thread adds load on the small cores and gains no latency
#else
    static constexpr double kPixelsPerThread = 65536;
#endif
    cv::Mat positions, fractions;  // x and y in fixed point, calculated by the first remap
    cv::Mat nearest;               // x and y rounded, calculated by the first nearest remap
    bool converted = false, rounded = false;

    void remapBilinear8(const cv::Mat& input, cv::Mat& output, const cv::Scalar& borderColor) {
        positions.create(x.size(), CV_16SC2);
        fractions.create(x.size(), CV_16UC1);
        output.create(x.size(), input.type());
#ifdef __aarch64__
        const cv::Vec4b border = borderColor;
        const RemapSource source{input.data, static_cast<int64_t>(input.step), input.cols, input.rows, border.val};
#endif
        cv::parallel_for_(
            cv::Range(0, output.rows),
            [&](const cv::Range& rows) {
                cv::Mat positionRows = positions.rowRange(rows), fractionRows = fractions.rowRange(rows);
                if(!converted) cv::convertMaps(x.rowRange(rows), y.rowRange(rows), positionRows, fractionRows, CV_16SC2);
#ifdef __aarch64__
                for(int y = rows.start; y < rows.end; ++y) {
                    remapRow(input.channels(), source, positions.ptr<int16_t>(y), fractions.ptr<uint16_t>(y), output.ptr(y), output.cols);
                }
#else
                cv::Mat outputRows = output.rowRange(rows);  // Same values as remapRow, which is slower without NEON
                cv::remap(input, outputRows, positionRows, fractionRows, cv::INTER_LINEAR, cv::BORDER_CONSTANT, borderColor);
#endif
            },
            static_cast<double>(output.total()) / kPixelsPerThread);
        converted = true;
    }

    void remapNearest(const cv::Mat& input, cv::Mat& output, const cv::Scalar& borderColor) {
        if(!rounded) {
            nearest.create(x.size(), CV_16SC2);
            cv::parallel_for_(
                cv::Range(0, x.rows),
                [&](const cv::Range& rows) {
                    cv::Mat nearestRows = nearest.rowRange(rows);
                    cv::convertMaps(x.rowRange(rows), y.rowRange(rows), nearestRows, cv::noArray(), CV_16SC2, true);
                },
                static_cast<double>(x.total()) / 65536);
            rounded = true;
        }
        cv::remap(input, output, nearest, cv::Mat(), cv::INTER_NEAREST, cv::BORDER_CONSTANT, borderColor);
    }

   public:
    cv::Mat x, y;

    PlaneMaps() = default;
    PlaneMaps(cv::Mat mapX, cv::Mat mapY) : x(std::move(mapX)), y(std::move(mapY)) {}

    void remap(const cv::Mat& input, cv::Mat& output, cv::InterpolationFlags interpolation, const cv::Scalar& borderColor) {
        if(interpolation == cv::INTER_NEAREST && x.type() == CV_32FC1 && y.type() == CV_32FC1) {
            remapNearest(input, output, borderColor);
            return;
        }
        if(interpolation != cv::INTER_LINEAR || input.depth() != CV_8U || input.channels() > 3) {
            cv::remap(input, output, x, y, interpolation, cv::BORDER_CONSTANT, borderColor);
            return;
        }
        remapBilinear8(input, output, borderColor);
    }
};

class FrameMaps {  // Call valuesChanged() after writing new values into full.x and full.y
    PlaneMaps halfResolution;
    bool halfResolutionValid = false;

   public:
    PlaneMaps full;

    FrameMaps() = default;
    FrameMaps(cv::Mat mapX, cv::Mat mapY) : full(std::move(mapX), std::move(mapY)) {}

    void valuesChanged() {  // Keeps the memory: allocating it again for every frame takes longer than the calculation
        full.converted = full.rounded = halfResolution.converted = halfResolution.rounded = halfResolutionValid = false;
    }

    PlaneMaps& chroma() {
        if(!halfResolutionValid) {
            const cv::Size size(full.x.cols / 2, full.x.rows / 2);
            cv::resize(full.x, halfResolution.x, size, 0, 0, cv::INTER_NEAREST);
            cv::resize(full.y, halfResolution.y, size, 0, 0, cv::INTER_NEAREST);
            halfResolution.x *= 0.5f;
            halfResolution.y *= 0.5f;
            halfResolutionValid = true;
        }
        return halfResolution;
    }
};

}  // namespace detail
}  // namespace dai
