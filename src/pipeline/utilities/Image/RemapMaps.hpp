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
    bool converted = false;

    void remapBilinear8(const cv::Mat& input, cv::Mat& output, const cv::Scalar& borderColor) {
        positions.create(x.size(), CV_16SC2);
        fractions.create(x.size(), CV_16UC1);
        output.create(x.size(), input.type());
#ifdef __aarch64__
        const uint8_t border[2] = {cv::saturate_cast<uint8_t>(borderColor[0]), cv::saturate_cast<uint8_t>(borderColor[1])};
        const RemapSource source{input.data, static_cast<int64_t>(input.step), input.cols, input.rows, border};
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

   public:
    cv::Mat x, y;

    PlaneMaps() = default;
    PlaneMaps(cv::Mat mapX, cv::Mat mapY) : x(std::move(mapX)), y(std::move(mapY)) {}

    void remap(const cv::Mat& input, cv::Mat& output, cv::InterpolationFlags interpolation, const cv::Scalar& borderColor) {
        if(interpolation != cv::INTER_LINEAR || input.depth() != CV_8U || input.channels() > 2) {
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
        full.converted = halfResolution.converted = halfResolutionValid = false;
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
