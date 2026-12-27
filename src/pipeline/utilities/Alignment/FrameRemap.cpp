#include "FrameRemap.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

#include "imgproc/Color.hpp"
#include "imgproc/Runtime.hpp"

namespace dai {
namespace detail {

namespace {

using imgproc::BorderValue;
using imgproc::ConstImageView;
using imgproc::Elem;
using imgproc::Image;
using imgproc::ImageView;
using imgproc::Interp;
using imgproc::Size;
using Type = ImgFrame::Type;

Image halfOf(const ConstImageView& map) {
    Image half(map.width() / 2, map.height() / 2, Elem::F32, 1);
    imgproc::halfMap(map, half.view());
    return half;
}

ConstImageView asU16(const ConstImageView& view) {
    return ConstImageView::wrap(view.data(), view.spanBytes(), view.width(), view.height(), view.stride(), Elem::U16, 1);
}

ImageView asU16(const ImageView& view) {
    return ImageView::wrap(view.data(), view.spanBytes(), view.width(), view.height(), view.stride(), Elem::U16, 1);
}

int pitchOf(const ConstImageView& src) {
    const auto elem = static_cast<std::int64_t>(imgproc::elemSize(src.elem()));
    if(src.stride() % elem != 0) throw std::runtime_error("FrameMap: the source stride is not a multiple of its element size");
    return static_cast<int>(src.stride() / elem);
}

void requirePlanes(const imgproc::ConstFramePlanes& in, const imgproc::FramePlanes& out, int count) {
    if(in.count != count || out.count != count) throw std::runtime_error("remapFrame: the input and output frames need " + std::to_string(count) + " planes");
}

void remapYuv(Type type, const imgproc::ConstFramePlanes& in, const imgproc::FramePlanes& out, FrameMap& map, Image& sourceBgr, Image& outputBgr) {
    const bool threePlanes = type == Type::YUV420p;
    requirePlanes(in, out, threePlanes ? 3 : 2);
    const auto& inY = in.view[0];
    const auto& outY = out.view[0];
    if(inY.width() % 2 || inY.height() % 2 || outY.width() % 2 || outY.height() % 2) throw std::runtime_error("remapFrame: YUV frames need even sizes");
    const auto& o = map.options();
    if(o.yuv == YuvRemap::Planes) {
        map.remapPlane(inY, outY, {o.border[0]});
        if(threePlanes) {
            map.remapPlane(in.view[1], out.view[1], {o.chromaBorder[0]}, true);
            map.remapPlane(in.view[2], out.view[2], {o.chromaBorder[1]}, true);
        } else {
            map.remapPlane(in.view[1], out.view[1], o.chromaBorder, true);
        }
        return;
    }
    imgproc::ensureImage(sourceBgr, inY.width(), inY.height(), Elem::U8, 3);
    imgproc::ensureImage(outputBgr, outY.width(), outY.height(), Elem::U8, 3);
    const auto chroma = type == Type::NV21 ? imgproc::ChromaOrder::VU : imgproc::ChromaOrder::UV;
    if(threePlanes) {
        imgproc::yuv420pToBgr(inY, in.view[1], in.view[2], {sourceBgr.view()});
    } else {
        imgproc::yuv420spToBgr(inY, in.view[1], {sourceBgr.view()}, chroma);
    }
    map.remapPlane(sourceBgr.view(), outputBgr.view(), o.border);
    if(threePlanes) {
        imgproc::bgrToYuv420p({outputBgr.view()}, outY, out.view[1], out.view[2]);
    } else {
        imgproc::bgrToYuv420sp({outputBgr.view()}, outY, out.view[1], chroma);
    }
}

}  // namespace

FrameMap::FrameMap(const ConstImageView& x, const ConstImageView& y, const FrameMapOptions& options) : opts(options), outputSize(x.size()) {
    const bool half = opts.yuv == YuvRemap::Planes && outputSize.width % 2 == 0 && outputSize.height % 2 == 0;
    switch(opts.interp) {
        case Interp::Nearest:
            mapX = x;
            mapY = y;
            if(half) {
                chromaMapX = halfOf(x);
                chromaMapY = halfOf(y);
            }
            break;
        case Interp::Linear:
        case Interp::Cubic:
            fixed = imgproc::FixedMap::fromFloat(x, y);
            if(half) {
                const Image hx = halfOf(x), hy = halfOf(y);
                chromaFixed = imgproc::FixedMap::fromFloat(hx.view(), hy.view());
            }
            break;
        case Interp::Area:
        case Interp::LinearExact:
            throw std::runtime_error("FrameMap: the interpolation must be Nearest, Linear or Cubic");
    }
}

imgproc::GatherMapView FrameMap::gatherMap(const ConstImageView& src, bool chroma) {
    const int pitch = pitchOf(src);
    for(const auto& g : gathers) {
        if(g.source == src.size() && g.pitch == pitch && g.channels == src.channels() && g.chroma == chroma) return g.map.view();
    }
    const ConstImageView x = chroma ? chromaMapX.view() : mapX, y = chroma ? chromaMapY.view() : mapY;
    if(x.empty()) throw std::runtime_error("FrameMap: no chroma map (YuvRemap::Planes and an even map size are needed)");
    if(gathers.size() >= 8) gathers.clear();
    gathers.push_back({src.size(), pitch, src.channels(), chroma, imgproc::GatherMap::fromFloat(x, y, src.size(), pitch, src.channels())});
    return gathers.back().map.view();
}

namespace {

void remapFixed(const ConstImageView& src, const ImageView& dst, const imgproc::FixedMapView& map, Interp interp, const BorderValue& border) {
    if(interp == Interp::Cubic && src.elem() == Elem::U8 && src.channels() == 2) {
        Image u(src.width(), src.height(), Elem::U8, 1), v(src.width(), src.height(), Elem::U8, 1);
        Image ru(dst.width(), dst.height(), Elem::U8, 1), rv(dst.width(), dst.height(), Elem::U8, 1);
        imgproc::split(src, {u.view(), v.view()});
        imgproc::remapCubic(u.view(), ru.view(), map, {border[0]});
        imgproc::remapCubic(v.view(), rv.view(), map, {border[1]});
        imgproc::merge({ru.view(), rv.view()}, dst);
    } else if(interp == Interp::Cubic) {
        imgproc::remapCubic(src, dst, map, border);
    } else {
        imgproc::remapLinear(src, dst, map, imgproc::Border::Constant, border);
    }
}

#if defined(__aarch64__)
constexpr double kMapNsPerPx = 2.0, kGatherNsPerPx = 1.5;
#else
constexpr double kMapNsPerPx = 1.0, kGatherNsPerPx = 0.6;
#endif

void remapConvertingBands(const ConstImageView& src, const ImageView& dst, const ConstImageView& mapX, const ConstImageView& mapY, const BorderValue& border) {
    const int width = dst.width(), height = dst.height();
    if(mapX.size() != dst.size() || mapY.size() != dst.size()) throw std::runtime_error("FrameMap: the output does not have the size of the map");
    constexpr int bandRows = 16;
    const int bands = (height + bandRows - 1) / bandRows;
    imgproc::parallelFor(bands, static_cast<double>(width) * height * (kMapNsPerPx + kGatherNsPerPx * src.channels()), [&](int band) {
        const imgproc::RectI rows{0, band * bandRows, width, std::min(bandRows, height - band * bandRows)};
        const auto map = imgproc::GatherMap::fromFloat(mapX.roi(rows), mapY.roi(rows), src.size(), pitchOf(src), src.channels());
        imgproc::gather(map.view(), src, dst.roi(rows), border);
    });
}

}  // namespace

FrameMap FrameMap::convertEachCall(const ConstImageView& x, const ConstImageView& y, const FrameMapOptions& options) {
    FrameMap map;
    map.opts = options;
    map.outputSize = x.size();
    map.mapX = x;
    map.mapY = y;
    map.eachCall = true;
    return map;
}

void FrameMap::remapPlane(const ConstImageView& src, const ImageView& dst, const BorderValue& border, bool chroma) {
    if(eachCall && chroma) {
        const Image x = halfOf(mapX), y = halfOf(mapY);
        remapConvertingBands(src, dst, x.view(), y.view(), border);
        return;
    }
    if(eachCall) {
        remapConvertingBands(src, dst, mapX, mapY, border);
        return;
    }
    if(opts.interp == Interp::Nearest) {
        imgproc::gather(gatherMap(src, chroma), src, dst, border);
        return;
    }
    const auto& map = chroma ? chromaFixed : fixed;
    if(map.empty()) throw std::runtime_error("FrameMap: no chroma map (YuvRemap::Planes and an even map size are needed)");
    remapFixed(src, dst, map.view(), opts.interp, border);
}

void remapPlanes(Type type, const imgproc::ConstFramePlanes& in, const imgproc::FramePlanes& out, FrameMap& map) {
    const auto& border = map.options().border;
    if(type == Type::NV12 || type == Type::NV21 || type == Type::YUV420p) {
        remapYuv(type, in, out, map, map.sourceBgr, map.outputBgr);
    } else if(type == Type::RGB888p || type == Type::BGR888p) {
        requirePlanes(in, out, 3);
        for(std::size_t plane = 0; plane < 3; ++plane) map.remapPlane(in.view[plane], out.view[plane], {border[plane]});
    } else if(type == Type::GRAYF16) {
        requirePlanes(in, out, 1);
        remapGrayF16(in.view[0], out.view[0], map);
    } else if(type == Type::GRAY8 || type == Type::RAW8 || type == Type::RAW10 || type == Type::RAW12 || type == Type::RAW14 || type == Type::RAW16
              || type == Type::RGB888i || type == Type::BGR888i) {
        requirePlanes(in, out, 1);
        map.remapPlane(in.view[0], out.view[0], border);
    } else {
        throw std::runtime_error("remapFrame: ImgFrame type " + std::to_string(static_cast<int>(type)) + " is not supported");
    }
}

void remapGrayF16(const ConstImageView& in, const ImageView& out, FrameMap& map) {
    if(in.elem() != Elem::F16 || in.channels() != 1 || out.elem() != Elem::F16 || out.channels() != 1) {
        throw std::runtime_error("remapGrayF16: the images must be F16 x 1");
    }
    if(map.options().interp == Interp::Nearest) {
        map.remapPlane(asU16(in), asU16(out), {65535.0});
    } else {
        map.remapPlane(in, out, {std::numeric_limits<double>::quiet_NaN()});
    }
}

void remapFrame(const ImgFrame& in, ImgFrame& out, FrameMap& map) {
    if(in.getType() != out.getType()) throw std::runtime_error("remapFrame: the input and output frames need the same type");
    remapPlanes(in.getType(), imgproc::planes(in), imgproc::planes(out), map);
}

}  // namespace detail
}  // namespace dai
