#pragma once

#include <algorithm>
#include <array>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "depthai/pipeline/datatype/ImgFrame.hpp"

namespace dai {
namespace detail {

inline cv::Mat planeView(ImgFrame& frame, size_t offset, int rows, int cols, int type, size_t stride) {
    auto data = frame.getData();
    const size_t rowBytes = static_cast<size_t>(cols) * CV_ELEM_SIZE(type);
    if(rows <= 0 || cols <= 0 || stride < rowBytes || offset > data.size() || rowBytes > data.size() - offset
       || static_cast<size_t>(rows - 1) > (data.size() - offset - rowBytes) / stride) {
        throw std::runtime_error("Align image plane exceeds its buffer or has an invalid stride");
    }
    return cv::Mat(rows, cols, type, data.data() + offset, stride);
}

inline bool hasInterleavedChroma(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::NV21;
}

inline bool isChromaSubsampled(ImgFrame::Type type) {
    return hasInterleavedChroma(type) || type == ImgFrame::Type::YUV420p;
}

inline cv::Mat yuvPlaneView(ImgFrame& frame, int plane) {
    const size_t stride = frame.getStride();
    if(plane == 0) {
        return planeView(frame, frame.fb.p1Offset, frame.getHeight(), frame.getWidth(), CV_8UC1, stride);
    }
    const bool interleaved = hasInterleavedChroma(frame.getType());
    if(!interleaved && stride % 2) throw std::runtime_error("Align requires an even YUV420p stride");
    const size_t second = frame.fb.p2Offset ? frame.fb.p2Offset : frame.fb.p1Offset + stride * frame.getHeight();
    const size_t third = frame.fb.p3Offset ? frame.fb.p3Offset : second + stride / 2 * (frame.getHeight() / 2);
    return planeView(
        frame, plane == 1 ? second : third, frame.getHeight() / 2, frame.getWidth() / 2, interleaved ? CV_8UC2 : CV_8UC1, interleaved ? stride : stride / 2);
}

inline cv::Mat nearestChromaMap(const cv::Mat& mapX, const cv::Mat& mapY, cv::Size chromaSize) {
    CV_Assert(mapX.type() == CV_32FC1 && mapY.type() == CV_32FC1 && mapX.size() == mapY.size());
    CV_Assert(mapX.cols >= 2 * chromaSize.width - 1 && mapX.rows >= 2 * chromaSize.height - 1);
    constexpr float kOutside = -1.0f;
    constexpr float kLargest = 32766.0f;
    const auto chromaSample = [](float lumaCoordinate) {  // The chroma sample of the luma pixel that nearest-neighbor picks; a NaN is outside
        const float bounded = lumaCoordinate >= kOutside ? (lumaCoordinate < kLargest ? lumaCoordinate : kLargest) : kOutside;
        return static_cast<short>(cvRound(bounded) >> 1);
    };
    cv::Mat fixedPointMap(chromaSize, CV_16SC2);
    cv::parallel_for_(cv::Range(0, chromaSize.height), [&](const cv::Range& rows) {
        for(int y = rows.start; y < rows.end; ++y) {
            const auto* lumaX = mapX.ptr<float>(2 * y);
            const auto* lumaY = mapY.ptr<float>(2 * y);
            auto* chroma = fixedPointMap.ptr<cv::Vec2s>(y);
            for(int x = 0; x < chromaSize.width; ++x) {
                chroma[x] = cv::Vec2s(chromaSample(lumaX[2 * x]), chromaSample(lumaY[2 * x]));
            }
        }
    });
    return fixedPointMap;
}

inline void remapFrame(ImgFrame& input, ImgFrame& output, const cv::Mat& mapX, const cv::Mat& mapY, cv::InterpolationFlags interpolation = cv::INTER_LINEAR) {
    if(!isChromaSubsampled(input.getType())) {
        cv::remap(input.getFrame(), output.getFrame(), mapX, mapY, cv::INTER_NEAREST, cv::BORDER_CONSTANT, cv::Scalar(0));
        return;
    }

    CV_Assert(input.getWidth() % 2 == 0 && input.getHeight() % 2 == 0 && output.getWidth() % 2 == 0 && output.getHeight() % 2 == 0);
    const auto inputY = yuvPlaneView(input, 0);
    auto outputY = yuvPlaneView(output, 0);
    CV_Assert(mapX.size() == outputY.size() && mapY.size() == outputY.size());

    const cv::Size chromaSize(output.getWidth() / 2, output.getHeight() / 2);
    cv::Mat chromaX, chromaY;
    if(interpolation == cv::INTER_NEAREST) {
        chromaX = nearestChromaMap(mapX, mapY, chromaSize);
    } else {
        cv::resize(mapX, chromaX, chromaSize, 0, 0, cv::INTER_NEAREST);
        cv::resize(mapY, chromaY, chromaSize, 0, 0, cv::INTER_NEAREST);
        chromaX *= 0.5f;
        chromaY *= 0.5f;
    }
    const int chromaPlanes = hasInterleavedChroma(input.getType()) ? 1 : 2;
    std::array<cv::Mat, 2> inputChroma, outputChroma;
    for(int plane = 0; plane < chromaPlanes; ++plane) {
        inputChroma[plane] = yuvPlaneView(input, plane + 1);
        outputChroma[plane] = yuvPlaneView(output, plane + 1);
    }

    constexpr double kLumaPixelsPerBand = 32768.0;
    const double bands = std::max(1.0, static_cast<double>(outputY.total()) / kLumaPixelsPerBand);
    cv::parallel_for_(
        cv::Range(0, chromaSize.height),
        [&](const cv::Range& chromaRows) {
            const cv::Range lumaRows(2 * chromaRows.start, 2 * chromaRows.end);
            auto lumaBand = outputY.rowRange(lumaRows);
            cv::remap(inputY, lumaBand, mapX.rowRange(lumaRows), mapY.rowRange(lumaRows), interpolation, cv::BORDER_CONSTANT, cv::Scalar(0));

            const cv::Mat bandX = chromaX.rowRange(chromaRows);
            const cv::Mat bandY = chromaY.empty() ? chromaY : chromaY.rowRange(chromaRows);
            for(int plane = 0; plane < chromaPlanes; ++plane) {
                auto chromaBand = outputChroma[plane].rowRange(chromaRows);
                cv::remap(inputChroma[plane], chromaBand, bandX, bandY, interpolation, cv::BORDER_CONSTANT, cv::Scalar(128, 128));
            }
        },
        bands);
}

}  // namespace detail
}  // namespace dai
