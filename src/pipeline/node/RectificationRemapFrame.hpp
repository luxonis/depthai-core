#pragma once

#include <memory>
#include <opencv2/core.hpp>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Rectification.hpp"

namespace dai {
namespace node {

/// The output keeps the input type, so only the types that every backend can write back are accepted.
inline void requireRectifiableType(ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    for(const auto supported : {Type::RAW8,
                                Type::GRAY8,
                                Type::RAW10,
                                Type::RAW12,
                                Type::RAW14,
                                Type::RAW16,
                                Type::RGB888i,
                                Type::BGR888i,
                                Type::RGB888p,
                                Type::BGR888p,
                                Type::YUV420p,
                                Type::NV12,
                                Type::NV21}) {
        if(type == supported) return;
    }
    throw std::invalid_argument("Rectification does not support input frame type " + std::to_string(static_cast<int>(type))
                                + "; convert the frame first, for example with ImageManip");
}

struct Rectification::RemapFrame {
    std::shared_ptr<ImgFrame> input;
    std::shared_ptr<ImgFrame> output;
    const cv::Mat& mapX;
    const cv::Mat& mapY;
};

}  // namespace node
}  // namespace dai
