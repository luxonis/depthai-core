#pragma once

#include <array>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/core/mat.hpp>

    #include "utility/CvMatViews.hpp"
#endif

namespace dai {
namespace utility {

enum class FramePixels {
    Gray,
    Bgr,
    Rgb,
};

inline bool isNativeFrameView(ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    for(const auto native : {Type::BGR888i,
                             Type::BGRF16F16F16i,
                             Type::RGB161616,
                             Type::RAW8,
                             Type::RAW10,
                             Type::RAW12,
                             Type::RAW14,
                             Type::RAW16,
                             Type::RAW32,
                             Type::GRAY8,
                             Type::GRAYF16}) {
        if(type == native) return true;
    }
    return false;
}

inline bool framePixelsSupported(ImgFrame::Type type, FramePixels) {
    using Type = ImgFrame::Type;
    for(const auto supported :
        {Type::GRAY8, Type::RAW8, Type::BGR888i, Type::RGB888i, Type::BGR888p, Type::RGB888p, Type::NV12, Type::NV21, Type::YUV420p, Type::YUV422i}) {
        if(type == supported) return true;
    }
    return false;
}

inline bool framePixelsIsView(ImgFrame::Type type, FramePixels format) {
    using Type = ImgFrame::Type;
    switch(format) {
        case FramePixels::Gray:
            return type == Type::GRAY8 || type == Type::RAW8;
        case FramePixels::Bgr:
            return type == Type::BGR888i;
        case FramePixels::Rgb:
            return type == Type::RGB888i;
    }
    return false;
}

inline void convertFramePixels(const ImgFrame& frame, FramePixels format, const imgproc::ImageView& out) {
    using Type = ImgFrame::Type;
    using imgproc::ChannelOrder;
    const auto type = frame.getType();
    const bool gray = format == FramePixels::Gray;
    const auto order = format == FramePixels::Rgb ? ChannelOrder::RGB : ChannelOrder::BGR;
    if(!framePixelsSupported(type, format) || framePixelsIsView(type, format)) {
        throw std::runtime_error("framePixels: ImgFrame type " + std::to_string(static_cast<int>(type)) + " has no conversion to the requested pixels");
    }
    const auto p = imgproc::planes(frame);
    if(type == Type::GRAY8 || type == Type::RAW8) {
        imgproc::grayToBgr(p.view[0], out);
    } else if(type == Type::BGR888i || type == Type::RGB888i) {
        if(gray) {
            imgproc::bgrToGray(p.view[0], out, type == Type::RGB888i ? ChannelOrder::RGB : ChannelOrder::BGR);
        } else {
            imgproc::swapRb(p.view[0], out);
        }
    } else if(type == Type::BGR888p || type == Type::RGB888p) {
        const auto planeOrder = type == Type::RGB888p ? ChannelOrder::RGB : ChannelOrder::BGR;
        if(gray) {
            imgproc::planarToGray(p.view[0], p.view[1], p.view[2], out, planeOrder);
        } else {
            const std::array<imgproc::ConstImageView, 3> sources = {p.view[0], p.view[1], p.view[2]};
            const std::array<int, 3> map = planeOrder == order ? std::array<int, 3>{0, 1, 2} : std::array<int, 3>{2, 1, 0};
            imgproc::moveChannels(sources.data(), 3, &out, 1, map.data());
        }
    } else if(type == Type::NV12 || type == Type::NV21) {
        imgproc::yuv420spToBgr(p.view[0], p.view[1], {out}, type == Type::NV21 ? imgproc::ChromaOrder::VU : imgproc::ChromaOrder::UV, order);
    } else if(type == Type::YUV420p) {
        imgproc::yuv420pToBgr(p.view[0], p.view[1], p.view[2], {out}, order);
    } else {
        imgproc::yuyvToBgr(p.view[0], {out}, order);
    }
}

inline imgproc::ConstImageView framePixels(const ImgFrame& frame, FramePixels format, imgproc::Image& buffer) {
    if(framePixelsIsView(frame.getType(), format)) return imgproc::alignedView(imgproc::planeView(frame, 0), buffer);
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const auto out = imgproc::ensureImage(buffer, width, height, imgproc::Elem::U8, format == FramePixels::Gray ? 1 : 3);
    convertFramePixels(frame, format, out);
    return out;
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

inline cv::Mat getCvFrameView(const ImgFrame& frame) {  // Caller keeps the frame buffer alive; the pixels are read-only
    ImgFrame view = frame;                              // OpenCV accessors are logically const but have no const overload.
    if(isNativeFrameView(frame.getType())) return view.getFrame();
    return view.getCvFrame();
}

#endif

}  // namespace utility
}  // namespace dai
