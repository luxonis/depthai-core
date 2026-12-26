#pragma once

#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "RemapMaps.hpp"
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

inline bool isInterleavedYuv(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::NV21;
}

inline cv::Mat yuvPlaneView(ImgFrame& frame, int plane) {
    const size_t stride = frame.getStride();
    if(plane == 0) {
        return planeView(frame, frame.fb.p1Offset, frame.getHeight(), frame.getWidth(), CV_8UC1, stride);
    }
    const bool interleaved = isInterleavedYuv(frame.getType());
    if(!interleaved && stride % 2) throw std::runtime_error("Align requires an even YUV420p stride");
    const size_t second = frame.fb.p2Offset ? frame.fb.p2Offset : frame.fb.p1Offset + stride * frame.getHeight();
    const size_t third = frame.fb.p3Offset ? frame.fb.p3Offset : second + stride / 2 * (frame.getHeight() / 2);
    return planeView(
        frame, plane == 1 ? second : third, frame.getHeight() / 2, frame.getWidth() / 2, interleaved ? CV_8UC2 : CV_8UC1, interleaved ? stride : stride / 2);
}

inline void remapFrame(ImgFrame& input, ImgFrame& output, FrameMaps& maps, cv::InterpolationFlags interpolation = cv::INTER_LINEAR) {
    const bool interleaved = isInterleavedYuv(input.getType());
    if(!interleaved && input.getType() != ImgFrame::Type::YUV420p) {
        auto outputFrame = output.getFrame();
        maps.full.remap(input.getFrame(), outputFrame, cv::INTER_NEAREST, cv::Scalar(0));
        return;
    }

    CV_Assert(input.getWidth() % 2 == 0 && input.getHeight() % 2 == 0 && output.getWidth() % 2 == 0 && output.getHeight() % 2 == 0);
    auto inputY = yuvPlaneView(input, 0);
    auto outputY = yuvPlaneView(output, 0);
    maps.full.remap(inputY, outputY, interpolation, cv::Scalar(0));

    for(int plane = 1; plane <= (interleaved ? 1 : 2); ++plane) {
        auto inputChroma = yuvPlaneView(input, plane);
        auto outputChroma = yuvPlaneView(output, plane);
        maps.chroma().remap(inputChroma, outputChroma, interpolation, cv::Scalar(128, 128));
    }
}

}  // namespace detail
}  // namespace dai
