#pragma once

#include <fmt/format.h>

#include <cstddef>
#include <memory>
#include <stdexcept>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"

namespace dai {
namespace detail {

inline constexpr const char* kAlignGroupDepthName = "depth";

inline bool isAlignGroupFrameType(ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    for(const auto supported : {Type::RAW16, Type::GRAY8, Type::RAW8, Type::NV12, Type::YUV420p, Type::RGB888i, Type::BGR888i, Type::RGB888p, Type::BGR888p}) {
        if(type == supported) return true;
    }
    return false;
}

inline std::shared_ptr<ImgFrame> alignGroupDepth(const MessageGroup& group) {
    const auto entry = group.group.find(kAlignGroupDepthName);
    auto depth = entry == group.group.end() ? nullptr : std::dynamic_pointer_cast<ImgFrame>(entry->second);
    if(!depth || depth->getType() != ImgFrame::Type::RAW16) {
        throw std::runtime_error("Align MessageGroup requires a RAW16 'depth' ImgFrame in millimeters");
    }
    return depth;
}

inline void validateAlignGroup(const MessageGroup& group, const ImgFrame& depth, const ImgTransformation& target) {
    const auto& source = depth.transformation;
    const auto [width, height] = source.getSize();
    if(width == 0 || height == 0 || width >= 32767 || height >= 32767) {
        throw std::runtime_error("Align MessageGroup dimensions must be between 1 and 32766");
    }
    const auto [targetWidth, targetHeight] = target.getSize();
    const bool oddSize = (width % 2) != 0 || (height % 2) != 0 || (targetWidth % 2) != 0 || (targetHeight % 2) != 0;
    for(const auto& entry : group.group) {
        const auto frame = std::dynamic_pointer_cast<ImgFrame>(entry.second);
        if(!frame || frame->getWidth() != width || frame->getHeight() != height || !isAlignGroupFrameType(frame->getType())) {
            throw std::runtime_error("Align MessageGroup entries must be supported ImgFrames registered to the depth pixel grid and transformation");
        }
        if(!frame->transformation.isEqualTransformation(source)) {
            throw std::runtime_error(
                fmt::format("Align MessageGroup entry '{}' must have the same intrinsics, extrinsics, distortion and pixel grid as depth", entry.first));
        }
        const auto layout = frame->getFrame();
        const size_t required = (layout.rows - 1) * layout.step[0] + layout.cols * layout.elemSize();
        if(required > frame->getData().size()) {
            throw std::runtime_error("Align MessageGroup frame buffer is smaller than its strided layout");
        }
        const bool chromaSubsampled = frame->getType() == ImgFrame::Type::NV12 || frame->getType() == ImgFrame::Type::YUV420p;
        if(chromaSubsampled && oddSize) {
            throw std::runtime_error("Align MessageGroup YUV frames require even dimensions");
        }
    }
}

}  // namespace detail
}  // namespace dai
