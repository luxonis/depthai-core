#include "imgproc/FrameViews.hpp"

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "imgproc/Image.hpp"

namespace dai {
namespace imgproc {

namespace {

using Type = ImgFrame::Type;

enum class Kind { None, Interleaved, Planar, TwoPlane420, ThreePlane420 };

struct Format {
    Kind kind = Kind::None;
    Elem elem = Elem::U8;
    int channels = 1;
};

Format formatOf(Type type) {
    switch(type) {
        case Type::BGR888i:
        case Type::RGB888i:
            return {Kind::Interleaved, Elem::U8, 3};
        case Type::YUV422i:
            return {Kind::Interleaved, Elem::U8, 2};
        case Type::RAW8:
        case Type::GRAY8:
            return {Kind::Interleaved, Elem::U8, 1};
        case Type::GRAYF16:
            return {Kind::Interleaved, Elem::F16, 1};
        case Type::RAW16:
        case Type::RAW14:
        case Type::RAW12:
        case Type::RAW10:
            return {Kind::Interleaved, Elem::U16, 1};
        case Type::RAW32:
            return {Kind::Interleaved, Elem::S32, 1};
        case Type::RGB161616:
            return {Kind::Interleaved, Elem::U16, 3};
        case Type::RGBF16F16F16i:
        case Type::BGRF16F16F16i:
            return {Kind::Interleaved, Elem::F16, 3};
        case Type::RGB888p:
        case Type::BGR888p:
            return {Kind::Planar, Elem::U8, 1};
        case Type::RGBF16F16F16p:
        case Type::BGRF16F16F16p:
            return {Kind::Planar, Elem::F16, 1};
        case Type::NV12:
        case Type::NV21:
            return {Kind::TwoPlane420, Elem::U8, 1};
        case Type::YUV420p:
            return {Kind::ThreePlane420, Elem::U8, 1};
        case Type::YUV444p:
        case Type::YUV422p:
        case Type::YUV400p:
        case Type::RGBA8888:
        case Type::LUT2:
        case Type::LUT4:
        case Type::LUT16:
        case Type::PACK10:
        case Type::PACK12:
        case Type::YUV444i:
        case Type::BITSTREAM:
        case Type::HDR:
        case Type::NONE:
            break;
    }
    return {};
}

struct Layout {
    std::int64_t offset = 0;
    int width = 0;
    int height = 0;
    std::int64_t stride = 0;
    Elem elem = Elem::U8;
    int channels = 1;
};

std::int64_t firstOffset(const ImgFrame& frame) {
    return frame.data && frame.fb.p1Offset < frame.data->getSize() ? frame.fb.p1Offset : 0;
}

Layout layoutOf(const ImgFrame& frame, int plane) {
    const Format f = formatOf(frame.getType());
    const int count = planeCount(frame.getType());
    if(count == 0) throw std::runtime_error("planeView: ImgFrame type " + std::to_string(static_cast<int>(frame.getType())) + " has no plane view");
    if(plane < 0 || plane >= count) throw std::runtime_error("planeView: plane " + std::to_string(plane) + " of " + std::to_string(count));
    const int w = static_cast<int>(frame.getWidth());
    const int h = static_cast<int>(frame.getHeight());
    const auto es = static_cast<std::int64_t>(elemSize(f.elem));
    const std::int64_t step = frame.getStride();
    switch(f.kind) {
        case Kind::Interleaved: {
            const std::int64_t rowBytes = es * f.channels * w;
            return {firstOffset(frame), w, h, frame.fb.stride == 0 ? rowBytes : static_cast<std::int64_t>(frame.fb.stride), f.elem, f.channels};
        }
        case Kind::Planar: {
            const bool explicitOffsets = frame.fb.p2Offset != 0 || frame.fb.p3Offset != 0;
            const std::int64_t p1 = firstOffset(frame);
            const std::int64_t area = step * h;
            const std::int64_t offsets[3] = {p1,
                                             explicitOffsets ? static_cast<std::int64_t>(frame.fb.p2Offset) : p1 + area,
                                             explicitOffsets ? static_cast<std::int64_t>(frame.fb.p3Offset) : p1 + 2 * area};
            return {offsets[plane], w, h, step, f.elem, 1};
        }
        case Kind::TwoPlane420: {
            const std::int64_t y = firstOffset(frame);
            if(plane == 0) return {y, w, h, step, Elem::U8, 1};
            return {y + frame.getPlaneStride(0), w / 2, h / 2, step, Elem::U8, 2};
        }
        case Kind::ThreePlane420: {
            const std::int64_t y = firstOffset(frame);
            if(plane == 0) return {y, w, h, step, Elem::U8, 1};
            const std::int64_t u = y + frame.getPlaneStride(0);
            const std::int64_t uToV = frame.fb.p3Offset > frame.fb.p2Offset ? frame.fb.p3Offset - frame.fb.p2Offset : (step / 2) * (h / 2);
            return {plane == 1 ? u : u + uToV, w / 2, h / 2, step / 2, Elem::U8, 1};
        }
        case Kind::None:
            break;
    }
    throw std::runtime_error("planeView: no layout");
}

ImageView viewOf(const ImgFrame& frame, int plane) {
    const Layout l = layoutOf(frame, plane);
    const auto memory = frame.data;
    const std::int64_t size = memory ? static_cast<std::int64_t>(memory->getSize()) : 0;
    const std::int64_t rowBytes = static_cast<std::int64_t>(elemSize(l.elem)) * l.channels * l.width;
    const std::int64_t required = l.offset + l.stride * (l.height - 1) + rowBytes;
    if(size < required) {
        throw std::runtime_error("ImgFrame doesn't have enough data to encode specified frame, required " + std::to_string(required) + ", actual "
                                 + std::to_string(size) + ". Maybe metadataOnly transfer was made?");
    }
    if(l.width <= 0 || l.height <= 0) {
        throw std::runtime_error("ImgFrame metadata not valid (width or height = 0)");
    }
    std::uint8_t* base = memory->getData().data();
    auto view = ImageView::wrap(base + l.offset, static_cast<std::size_t>(size - l.offset), l.width, l.height, l.stride, l.elem, l.channels);
    view.hold(memory);
    return view;
}

}  // namespace

int planeCount(ImgFrame::Type type) {
    switch(formatOf(type).kind) {
        case Kind::Interleaved:
            return 1;
        case Kind::TwoPlane420:
            return 2;
        case Kind::Planar:
        case Kind::ThreePlane420:
            return 3;
        case Kind::None:
            break;
    }
    return 0;
}

ConstImageView planeView(const ImgFrame& frame, int plane) {
    return viewOf(frame, plane);
}

ConstImageView alignedPlaneView(const ImgFrame& frame, int plane, Image& copy) {
    return alignedView(viewOf(frame, plane), copy);
}

ImageView planeView(ImgFrame& frame, int plane) {
    return viewOf(frame, plane);
}

ConstFramePlanes planes(const ImgFrame& frame) {
    ConstFramePlanes p;
    p.count = planeCount(frame.getType());
    for(int i = 0; i < p.count; ++i) {
        const auto k = static_cast<size_t>(i);
        p.view[k] = alignedView(viewOf(frame, i), p.copy[k]);
    }
    return p;
}

FramePlanes planes(ImgFrame& frame) {
    FramePlanes p;
    p.count = planeCount(frame.getType());
    for(int i = 0; i < p.count; ++i) p.view[static_cast<size_t>(i)] = viewOf(frame, i);
    return p;
}

void prepareOutput(ImgFrame& frame, ImgFrame::Type type, int width, int height) {
    const Format f = formatOf(type);
    if(f.kind == Kind::None) throw std::runtime_error("prepareOutput: ImgFrame type " + std::to_string(static_cast<int>(type)) + " has no plane view");
    if(width <= 0 || height <= 0) throw std::runtime_error("prepareOutput: invalid size " + std::to_string(width) + "x" + std::to_string(height));
    const auto es = static_cast<unsigned>(elemSize(f.elem));
    const auto w = static_cast<unsigned>(width);
    const auto h = static_cast<unsigned>(height);
    unsigned stride = w * es;
    unsigned p2 = 0;
    unsigned p3 = 0;
    std::size_t total = 0;
    switch(f.kind) {
        case Kind::Interleaved:
            stride = w * es * static_cast<unsigned>(f.channels);
            total = static_cast<std::size_t>(stride) * h;
            break;
        case Kind::Planar:
            p2 = w * h * es;
            p3 = 2 * p2;
            total = 3 * static_cast<std::size_t>(p2);
            break;
        case Kind::TwoPlane420:
            p2 = p3 = w * h;
            total = static_cast<std::size_t>(w) * h * 3 / 2;
            break;
        case Kind::ThreePlane420:
            p2 = w * h;
            p3 = p2 + w * h / 4;
            total = static_cast<std::size_t>(w) * h * 3 / 2;
            break;
        case Kind::None:
            break;
    }
    frame.setType(type);
    frame.setSize(w, h);
    frame.fb.stride = stride;
    frame.fb.p1Offset = 0;
    frame.fb.p2Offset = p2;
    frame.fb.p3Offset = p3;
    if(!frame.data || frame.data.use_count() != 1 || frame.data->getSize() != total
       || reinterpret_cast<std::uintptr_t>(frame.data->getData().data()) % es != 0) {
        frame.data = std::make_shared<UninitMemory>(total);
    }
}

}  // namespace imgproc
}  // namespace dai
