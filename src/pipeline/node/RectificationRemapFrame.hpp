#pragma once

#include <memory>
#include <opencv2/core.hpp>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Rectification.hpp"

namespace dai {
namespace node {

/// Every backend publishes this type, so the output type does not depend on the backend or on bypass.
inline ImgFrame::Type rectifiedOutputType(ImgFrame::Type input) {
    return input == ImgFrame::Type::YUV422i ? ImgFrame::Type::BGR888i : input;  // setCvFrame cannot encode YUV422i
}

struct Rectification::RemapFrame {
    std::shared_ptr<ImgFrame> input;
    std::shared_ptr<ImgFrame> output;
    const cv::Mat& mapX;
    const cv::Mat& mapY;
};

}  // namespace node
}  // namespace dai
