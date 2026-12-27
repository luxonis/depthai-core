#include "depthai/utility/ColorizeDepthFrame.hpp"

#include <cstring>
#include <memory>

#include "imgproc/FrameViews.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Lut.hpp"
#include "utility/CvMatViews.hpp"
#include "utility/ImgFrameView.hpp"

namespace dai {
namespace utility {

namespace {

void colorize(const imgproc::ConstImageView& depth, const imgproc::ImageView& dst, float minDepth, float maxDepth, int colormap, bool useLog) {
    thread_local imgproc::DepthColorizer colorizer;
    colorizer.colorize(depth, dst, minDepth, maxDepth, colormap, useLog);
}

}  // namespace

cv::Mat colorizeDepthFrame(const cv::Mat& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    if(frame.empty() || frame.channels() != 1) {
        return cv::Mat::zeros(frame.size(), CV_8UC3);
    }

    try {
        cv::Mat colored(frame.size(), CV_8UC3);
        imgproc::Image unaligned;
        const auto src = imgproc::alignedView(utility::constView(frame), unaligned);
        const auto dst = utility::mutableView(colored);
        colorize(src, dst, minDepth, maxDepth, colormap, useLog);
        return colored;
    } catch(const std::exception&) {
        return cv::Mat::zeros(frame.size(), CV_8UC3);
    }
}

ImgFrame colorizeDepthFrame(const ImgFrame& frame, float minDepth, float maxDepth, cv::ColormapTypes colormap, bool useLog) {
    try {
        if(!isNativeFrameView(frame.getType()) || frame.getWidth() == 0 || frame.getHeight() == 0) {
            const cv::Mat src = getCvFrameView(frame);
            cv::Mat colored = colorizeDepthFrame(src, minDepth, maxDepth, colormap, useLog);

            ImgFrame output;
            output.setMetadata(frame);
            output.setCvFrame(colored, ImgFrame::Type::BGR888i);
            return output;
        }
        imgproc::Image unaligned;
        const auto src = imgproc::alignedPlaneView(frame, 0, unaligned);
        const auto width = frame.getWidth();
        const auto height = frame.getHeight();
        ImgFrame output;
        output.setMetadata(frame);
        output.setType(ImgFrame::Type::BGR888i);
        output.setSize(width, height);
        output.fb.stride = width * 3;
        output.fb.p1Offset = 0;
        output.data = std::make_shared<imgproc::UninitMemory>(static_cast<std::size_t>(width) * height * 3);
        const auto dst = imgproc::planeView(output, 0);
        if(src.channels() == 1) {
            colorize(src, dst, minDepth, maxDepth, colormap, useLog);
        } else {
            std::memset(dst.data(), 0, dst.spanBytes());
        }
        return output;
    } catch(const std::exception&) {
        ImgFrame output;
        if(frame.getWidth() > 0 && frame.getHeight() > 0) {
            output.setSize(frame.getWidth(), frame.getHeight());
            output.setType(ImgFrame::Type::BGR888i);
            std::vector<uint8_t> zeros(static_cast<size_t>(frame.getWidth()) * frame.getHeight() * 3, 0);
            output.setData(std::move(zeros));
        }
        return output;
    }
}

}  // namespace utility
}  // namespace dai
