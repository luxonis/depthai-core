#pragma once

#include <memory>
#include <opencv2/core.hpp>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Rectification.hpp"

namespace dai {
namespace node {

struct Rectification::RemapFrame {
    std::shared_ptr<ImgFrame> input;
    std::shared_ptr<ImgFrame> output;
    const cv::Mat& mapX;
    const cv::Mat& mapY;
};

}  // namespace node
}  // namespace dai
