#pragma once

#include <cstdint>
#include <vector>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"

namespace dai {
namespace detail {
enum class YuvRemap {
    ViaBgr,
    Planes,
};

struct FrameMapOptions {
    imgproc::Interp interp = imgproc::Interp::Linear;
    imgproc::BorderValue border{};
    imgproc::BorderValue chromaBorder{128.0, 128.0, 128.0, 128.0};
    YuvRemap yuv = YuvRemap::ViaBgr;
};

class FrameMap {
   public:
    FrameMap() = default;
    FrameMap(const imgproc::ConstImageView& mapX, const imgproc::ConstImageView& mapY, const FrameMapOptions& options);

    static FrameMap convertEachCall(const imgproc::ConstImageView& mapX, const imgproc::ConstImageView& mapY, const FrameMapOptions& options);

    imgproc::Size size() const {
        return outputSize;
    }
    const FrameMapOptions& options() const {
        return opts;
    }

    void remapPlane(const imgproc::ConstImageView& src, const imgproc::ImageView& dst, const imgproc::BorderValue& border, bool chroma = false);

   private:
    struct Gather {
        imgproc::Size source;
        int pitch = 0;
        int channels = 0;
        bool chroma = false;
        imgproc::GatherMap map;
    };

    imgproc::GatherMapView gatherMap(const imgproc::ConstImageView& src, bool chroma);
    friend void remapPlanes(ImgFrame::Type type, const imgproc::ConstFramePlanes& in, const imgproc::FramePlanes& out, FrameMap& map);

    FrameMapOptions opts;
    imgproc::Size outputSize;
    imgproc::ConstImageView mapX, mapY;
    bool eachCall = false;
    imgproc::FixedMap fixed, chromaFixed;
    imgproc::Image chromaMapX, chromaMapY;
    std::vector<Gather> gathers;
    imgproc::Image sourceBgr, outputBgr;
};

void remapPlanes(ImgFrame::Type type, const imgproc::ConstFramePlanes& in, const imgproc::FramePlanes& out, FrameMap& map);
void remapFrame(const ImgFrame& in, ImgFrame& out, FrameMap& map);
void remapGrayF16(const imgproc::ConstImageView& in, const imgproc::ImageView& out, FrameMap& map);
}  // namespace detail
}  // namespace dai
