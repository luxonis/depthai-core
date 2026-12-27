#pragma once

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT

    #include <opencv2/core/mat.hpp>

    #include "depthai/pipeline/datatype/ImgFrame.hpp"

namespace dai {
namespace utility {

    #if defined(__x86_64__) && (defined(__GNUC__) || defined(__clang__)) && !defined(_MSC_VER) && !defined(DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4)
        #define DEPTHAI_HAVE_NV12_AVX2 1
    #endif

inline bool hasTwoPlaneAvx2FastPath(int width, int height) {
    #ifdef DEPTHAI_HAVE_NV12_AVX2
    static const bool hasAvx2 = __builtin_cpu_supports("avx2");
    return hasAvx2 && width >= 16 && height >= 2 && (width % 2 == 0) && (height % 2 == 0);
    #else
    (void)width;
    (void)height;
    return false;
    #endif
}

inline cv::Mat getCvFrameView(const ImgFrame& frame) {  // Caller keeps the frame buffer alive; the pixels are read-only
    ImgFrame view = frame;                              // OpenCV accessors are logically const but have no const overload.
    const auto type = frame.getType();
    if(type == ImgFrame::Type::BGR888i || type == ImgFrame::Type::BGRF16F16F16i || type == ImgFrame::Type::RGB161616 || type == ImgFrame::Type::RAW8
       || type == ImgFrame::Type::RAW10 || type == ImgFrame::Type::RAW12 || type == ImgFrame::Type::RAW14 || type == ImgFrame::Type::RAW16
       || type == ImgFrame::Type::RAW32 || type == ImgFrame::Type::GRAY8 || type == ImgFrame::Type::GRAYF16) {
        return view.getFrame();
    }
    return view.getCvFrame();
}

bool neutralNv12ToGray(const cv::Mat& luma, const cv::Mat& chroma, cv::Mat& gray);  // Same pixels as NV12 -> BGR -> gray; false if the image has color
bool neutralNv12ToGray(const ImgFrame& frame, cv::Mat& gray);                       // Also false if the frame is not NV12
void setNeutralNv12(ImgFrame& frame, const cv::Mat& gray);                          // Same pixels as gray -> BGR -> NV12

}  // namespace utility
}  // namespace dai

#endif
