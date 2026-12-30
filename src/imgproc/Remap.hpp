#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
using BorderValue = std::array<double, 4>;

struct FixedMapView {
    ConstImageView xy;
    ConstImageView frac;
    Size size() const {
        return xy.size();
    }
};

class FixedMap {
   public:
    FixedMap() = default;
    explicit FixedMap(Size size);
    static FixedMap fromFloat(const ConstImageView& mapX, const ConstImageView& mapY);
    static FixedMap fromFloat(const ConstImageView& mapXY);
    FixedMapView view() const;
    ImageView xy() {
        return xyImage.view();
    }
    ImageView frac() {
        return fracImage.view();
    }
    Size size() const {
        return {xyImage.width(), xyImage.height()};
    }
    bool empty() const {
        return xyImage.width() == 0;
    }

   private:
    Image xyImage, fracImage;
};

struct GatherMapView {
    ConstImageView offsets;
    int pitch = 0;
    int channels = 1;
};

class GatherMap {
   public:
    GatherMap() = default;
    static GatherMap fromFloat(const ConstImageView& mapX, const ConstImageView& mapY, Size source, int pitch, int channels = 1);
    static GatherMap compose(const GatherMapView& outer, const GatherMapView& inner);
    GatherMapView view() const {
        return {offsetImage.view(), pitchElems, channelCount};
    }
    Size size() const {
        return {offsetImage.width(), offsetImage.height()};
    }
    bool empty() const {
        return offsetImage.width() == 0;
    }

   private:
    Image offsetImage;
    int pitchElems = 0;
    int channelCount = 1;
};

struct GatherPlane {
    ConstImageView src;
    ImageView dst;
    BorderValue border{};
};

void fixedMap(const ConstImageView& mapX, const ConstImageView& mapY, const ImageView& xy, const ImageView& frac);
void halfMap(const ConstImageView& map, const ImageView& out);
void gather(const GatherMapView& map, const GatherPlane* planes, std::size_t count);
void gather(const GatherMapView& map, const ConstImageView& src, const ImageView& dst, const BorderValue& border = {});
void remapLinear(const ConstImageView& src, const ImageView& dst, const FixedMapView& map, Border border = Border::Constant, const BorderValue& value = {});
void remapCubic(const ConstImageView& src, const ImageView& dst, const FixedMapView& map, const BorderValue& border = {});
}  // namespace imgproc
}  // namespace dai
