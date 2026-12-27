#pragma once

#include <opencv2/imgproc.hpp>
#include <utility>

#include "BilinearRemap.hpp"

namespace dai {
namespace detail {

class PlaneMaps {
    cv::Mat positions, fractions;  // x and y in fixed point, calculated once

    void remapBilinear8(const cv::Mat& input, cv::Mat& output, const cv::Scalar& borderColor) const {
        output.create(positions.size(), input.type());
#ifdef __aarch64__
        const uint8_t border[2] = {cv::saturate_cast<uint8_t>(borderColor[0]), cv::saturate_cast<uint8_t>(borderColor[1])};
        const RemapSource source{input.data, static_cast<int64_t>(input.step), input.cols, input.rows, border};
        constexpr double kPixelsPerThread = 4e6;  // Below 4K a second thread adds load on the small cores and gains no latency
        cv::parallel_for_(
            cv::Range(0, output.rows),
            [&](const cv::Range& rows) {
                for(int y = rows.start; y < rows.end; ++y) {
                    remapRow(input.channels(), source, positions.ptr<int16_t>(y), fractions.ptr<uint16_t>(y), output.ptr(y), output.cols);
                }
            },
            static_cast<double>(output.total()) / kPixelsPerThread);
#else
        cv::remap(input, output, positions, fractions, cv::INTER_LINEAR, cv::BORDER_CONSTANT, borderColor);  // Same values; remapRow is slower without NEON
#endif
    }

   public:
    cv::Mat x, y;

    PlaneMaps() = default;
    PlaneMaps(cv::Mat mapX, cv::Mat mapY) : x(std::move(mapX)), y(std::move(mapY)) {}

    void remap(const cv::Mat& input, cv::Mat& output, cv::InterpolationFlags interpolation, const cv::Scalar& borderColor) {
        if(interpolation != cv::INTER_LINEAR || input.depth() != CV_8U || input.channels() > 2) {
            cv::remap(input, output, x, y, interpolation, cv::BORDER_CONSTANT, borderColor);
            return;
        }
        if(positions.empty()) cv::convertMaps(x, y, positions, fractions, CV_16SC2);
        remapBilinear8(input, output, borderColor);
    }
};

class FrameMaps {  // Create it again when the values of the maps change
    PlaneMaps halfResolution;

   public:
    PlaneMaps full;

    FrameMaps() = default;
    FrameMaps(cv::Mat mapX, cv::Mat mapY) : full(std::move(mapX), std::move(mapY)) {}

    PlaneMaps& chroma() {
        if(halfResolution.x.empty()) {
            const cv::Size size(full.x.cols / 2, full.x.rows / 2);
            cv::resize(full.x, halfResolution.x, size, 0, 0, cv::INTER_NEAREST);
            cv::resize(full.y, halfResolution.y, size, 0, 0, cv::INTER_NEAREST);
            halfResolution.x *= 0.5f;
            halfResolution.y *= 0.5f;
        }
        return halfResolution;
    }
};

}  // namespace detail
}  // namespace dai
