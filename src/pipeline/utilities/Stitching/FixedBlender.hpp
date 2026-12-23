#pragma once

#include <array>
#include <cstddef>
#include <vector>

#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"
#include "imgproc/Stitch.hpp"

namespace dai {
namespace utilities {

class FixedBlender {
   public:
    using Gain = std::array<double, 4>;

    struct Source {
        imgproc::PointI tl;
        imgproc::Image mask;
        imgproc::Image seamMask;
        Gain gain{1.0, 1.0, 1.0, 1.0};
        imgproc::FixedMap map;
    };

    void prepare(const imgproc::RectI& canvas, const std::vector<Source>& sources, int bandWidth, imgproc::Border borderMode);

    std::vector<imgproc::Image> prepareBlended(const imgproc::RectI& canvas,
                                               std::vector<Source> sources,
                                               const std::vector<imgproc::ConstImageView>& images,
                                               imgproc::SeamMethod seamMethod,
                                               double seamResolution,
                                               imgproc::Border borderMode);

    void blend(const std::vector<imgproc::ConstImageView>& images,
               const imgproc::ImageView& dst);  // Also moves the exposure gains toward this group's overlaps

   private:
    struct Part {
        std::size_t piece;
        imgproc::RectI rect;
        imgproc::Image weight;
    };
    struct Strip {
        imgproc::RectI rect;
        imgproc::Image mask;
        std::vector<Part> parts;
        imgproc::Image sum;
        imgproc::Image blended;
    };
    struct Piece {
        std::size_t source;
        imgproc::RectI used;
        imgproc::Image own;
        imgproc::FixedMap map;
        imgproc::Image exposed;
    };
    struct OverlapSamples {
        std::size_t first;
        std::size_t second;
        double pixels;
        std::vector<imgproc::PointI> inFirst;
        std::vector<imgproc::PointI> inSecond;
    };

    void updateGains(const std::vector<imgproc::ConstImageView>& images, double rate);
    void compose(const std::vector<imgproc::ConstImageView>& images, const imgproc::ImageView& dst, int channels);

    imgproc::RectI canvas;
    std::size_t sourceCount = 0;
    imgproc::Border borderMode = imgproc::Border::Constant;
    std::vector<Piece> pieces;
    std::vector<Strip> strips;
    std::vector<Gain> gains;
    std::vector<OverlapSamples> overlapSamples;
    std::vector<imgproc::Image> bgr;
    imgproc::Image gray;
};

}  // namespace utilities
}  // namespace dai
