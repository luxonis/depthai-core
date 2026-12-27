#include "imgproc/Remap.hpp"

#include <dai_imgproc.h>

#include <cstring>
#include <vector>

#include "imgproc/Convert.hpp"
#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

FixedMap::FixedMap(Size size) : xyImage(size.width, size.height, Elem::S16, 2), fracImage(size.width, size.height, Elem::U16, 1) {}

FixedMap FixedMap::fromFloat(const ConstImageView& mapX, const ConstImageView& mapY) {
    FixedMap m(mapX.size());
    fixedMap(mapX, mapY, m.xy(), m.frac());
    return m;
}

FixedMap FixedMap::fromFloat(const ConstImageView& mapXY) {
    FixedMap m(mapXY.size());
    check(dai_remap_fixed_map(mapXY.abi(), nullptr, m.xy().abi(), m.frac().abi()), "FixedMap::fromFloat");
    return m;
}

FixedMapView FixedMap::view() const {
    return {xyImage.view(), fracImage.view()};
}

GatherMap GatherMap::fromFloat(const ConstImageView& mapX, const ConstImageView& mapY, Size source, int pitch, int channels) {
    GatherMap m;
    m.offsetImage = Image(mapX.width(), mapX.height(), Elem::S32, 1);
    m.pitchElems = pitch;
    m.channelCount = channels;
    check(dai_remap_gather_map(mapX.abi(), mapY.abi(), source.width, source.height, pitch, channels, m.offsetImage.view().abi()), "GatherMap::fromFloat");
    return m;
}

GatherMap GatherMap::compose(const GatherMapView& outer, const GatherMapView& inner) {
    GatherMap m;
    m.offsetImage = Image(inner.offsets.width(), inner.offsets.height(), Elem::S32, 1);
    m.pitchElems = outer.pitch;
    m.channelCount = outer.channels;
    if(inner.channels != 1) check(DAI_ERROR_ARG, "GatherMap::compose");
    check(dai_remap_compose_gather(outer.offsets.abi(), inner.offsets.abi(), inner.pitch, m.offsetImage.view().abi()), "GatherMap::compose");
    return m;
}

void fixedMap(const ConstImageView& mapX, const ConstImageView& mapY, const ImageView& xy, const ImageView& frac) {
    check(dai_remap_fixed_map(mapX.abi(), mapY.abi(), xy.abi(), frac.abi()), "fixedMap");
}

void halfMap(const ConstImageView& map, const ImageView& out) {
    check(dai_remap_half_map(map.abi(), out.abi()), "halfMap");
}

void gather(const GatherMapView& map, const GatherPlane* planes, std::size_t count) {
    if(count == 0 || count > 4) check(DAI_ERROR_ARG, "gather");
    std::array<DaiImage, 4> srcs{}, dsts{};
    std::array<double, 16> values{};
    for(std::size_t i = 0; i < count; ++i) {
        srcs[i] = *planes[i].src.abi();
        dsts[i] = *planes[i].dst.abi();
        std::memcpy(&values[4 * i], planes[i].border.data(), sizeof(double) * 4);
    }
    check(dai_remap_gather(map.offsets.abi(), map.pitch, map.channels, srcs.data(), dsts.data(), static_cast<std::int32_t>(count), values.data()), "gather");
}

void gather(const GatherMapView& map, const ConstImageView& src, const ImageView& dst, const BorderValue& border) {
    const GatherPlane plane{src, dst, border};
    gather(map, &plane, 1);
}

namespace {

bool viaF32(const ConstImageView& src, const ImageView& dst) {
    const auto area = [](const ConstImageView& v) { return static_cast<std::int64_t>(v.width()) * v.height(); };
    return src.elem() == Elem::F16 && dst.elem() == Elem::F16 && src.channels() == 1 && dst.channels() == 1 && 4 * area(dst) >= area(src);
}

template <typename F>
void remapAny(const ConstImageView& src, const ImageView& dst, F remap) {
    if(viaF32(src, dst)) {
        Image s32(src.width(), src.height(), Elem::F32, 1), d32(dst.width(), dst.height(), Elem::F32, 1);
        convertScale(src, s32.view());
        remap(s32.view(), d32.view());
        convertScale(d32.view(), dst);
    } else {
        remap(src, dst);
    }
}

}  // namespace

void remapLinear(const ConstImageView& src, const ImageView& dst, const FixedMapView& map, Border border, const BorderValue& value) {
    remapAny(src, dst, [&](const ConstImageView& s, const ImageView& d) {
        check(dai_remap_linear(s.abi(), d.abi(), map.xy.abi(), map.frac.abi(), static_cast<std::int32_t>(border), value.data()), "remapLinear");
    });
}

void remapCubic(const ConstImageView& src, const ImageView& dst, const FixedMapView& map, const BorderValue& border) {
    remapAny(src, dst, [&](const ConstImageView& s, const ImageView& d) {
        check(dai_remap_cubic(s.abi(), d.abi(), map.xy.abi(), map.frac.abi(), border.data()), "remapCubic");
    });
}

}  // namespace imgproc
}  // namespace dai
