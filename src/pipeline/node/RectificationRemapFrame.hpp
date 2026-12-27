#pragma once

#include <array>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "depthai/common/DistortionRefinement.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Image.hpp"
#include "pipeline/utilities/Alignment/FrameRemap.hpp"

namespace dai {
namespace node {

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

struct RectificationMap {
    imgproc::UndistortParams params;
    imgproc::Size size;
    std::optional<DistortionRefinement> refinement;
    detail::FrameMap frameMap;

    std::array<imgproc::Image, 2> floatMaps() const;
};

struct Rectification::RemapFrame {
    std::shared_ptr<ImgFrame> input;
    std::shared_ptr<ImgFrame> output;
    RectificationMap& map;
};

}  // namespace node
}  // namespace dai
