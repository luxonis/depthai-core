#pragma once

#include <fmt/format.h>

#include <cstddef>
#include <memory>
#include <stdexcept>
#include <vector>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"

namespace dai {
namespace detail {

inline constexpr const char* kAlignGroupDepthName = "depth";

inline bool isChromaSubsampled(ImgFrame::Type type) {
    return type == ImgFrame::Type::NV12 || type == ImgFrame::Type::YUV420p;
}

inline bool isAlignGroupFrameType(ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    for(const auto supported : {Type::RAW16, Type::GRAY8, Type::RAW8, Type::NV12, Type::YUV420p, Type::RGB888i, Type::BGR888i, Type::RGB888p, Type::BGR888p}) {
        if(type == supported) return true;
    }
    return false;
}

struct AlignGroupPlane {
    size_t offset;
    size_t rows;
    size_t rowBytes;
    size_t stride;
};

inline bool alignGroupPlaneFits(const AlignGroupPlane& plane, size_t dataSize) {
    if(plane.rows == 0 || plane.rowBytes == 0 || plane.stride < plane.rowBytes || plane.offset > dataSize || plane.rowBytes > dataSize - plane.offset) {
        return false;
    }
    return plane.rows - 1 <= (dataSize - plane.offset - plane.rowBytes) / plane.stride;
}

inline std::vector<AlignGroupPlane> alignGroupPlanes(const ImgFrame& frame) {
    using Type = ImgFrame::Type;
    const size_t width = frame.getWidth();
    const size_t height = frame.getHeight();
    const size_t stride = frame.getStride();
    const size_t first = frame.fb.p1Offset;
    const Type type = frame.getType();
    if(type == Type::NV12) {
        const size_t chroma = frame.fb.p2Offset ? frame.fb.p2Offset : first + stride * height;
        return {{first, height, width, stride}, {chroma, height / 2, width / 2 * 2, stride}};
    }
    if(type == Type::YUV420p) {
        const size_t second = frame.fb.p2Offset ? frame.fb.p2Offset : first + stride * height;
        const size_t third = frame.fb.p3Offset ? frame.fb.p3Offset : second + stride / 2 * (height / 2);
        return {{first, height, width, stride}, {second, height / 2, width / 2, stride / 2}, {third, height / 2, width / 2, stride / 2}};
    }
    if(type == Type::RGB888p || type == Type::BGR888p) {
        const size_t planeSize = stride * height;
        const size_t second = frame.fb.p2Offset > first ? frame.fb.p2Offset : first + planeSize;
        const size_t third = frame.fb.p3Offset > frame.fb.p2Offset ? frame.fb.p3Offset : first + 2 * planeSize;
        return {{first, height, width, stride}, {second, height, width, stride}, {third, height, width, stride}};
    }
    const size_t bytesPerPixel = (type == Type::RGB888i || type == Type::BGR888i) ? 3 : (type == Type::RAW16 ? 2 : 1);
    return {{first, height, width * bytesPerPixel, stride}};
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
        if(isChromaSubsampled(frame->getType()) && oddSize) {
            throw std::runtime_error("Align MessageGroup YUV frames require even dimensions");
        }
        const size_t dataSize = frame->getData().size();
        for(const auto& plane : alignGroupPlanes(*frame)) {
            if(!alignGroupPlaneFits(plane, dataSize)) {
                throw std::runtime_error("Align MessageGroup frame buffer is smaller than its strided layout");
            }
        }
    }
}

}  // namespace detail
}  // namespace dai
