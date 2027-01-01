#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/node/Stitching.hpp"
#include "imgproc/Arith.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Stitch.hpp"

namespace dai {
namespace utilities {

using node::Stitching;

namespace stitching {

constexpr double REGISTRATION_RESOLUTION = 0.6;
constexpr double SEAM_ESTIMATION_RESOLUTION = 0.1;
constexpr double COMPOSITING_RESOLUTION = -1.0;
constexpr float MATCH_CONFIDENCE = 0.3f;
constexpr float BLEND_STRENGTH = 5.0f;
constexpr int ORB_FEATURE_BUDGET = 1500;

inline imgproc::WarpKind warpKind(CameraModel model) {  // Fisheye/RadialDivision have no projection surface (only pinhole distortion)
    switch(model) {
        case CameraModel::Equirectangular:
            return imgproc::WarpKind::Spherical;
        case CameraModel::Perspective:
            return imgproc::WarpKind::Plane;
        case CameraModel::Cylindrical:
            return imgproc::WarpKind::Cylindrical;
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    throw std::invalid_argument(std::string("Stitching cannot warp onto the ") + std::string(toString(model)) + " camera model");
}

inline imgproc::SeamMethod seamMethod(Stitching::SeamFinder finder) {
    switch(finder) {
        case Stitching::SeamFinder::NONE:
            return imgproc::SeamMethod::None;
        case Stitching::SeamFinder::VORONOI:
            return imgproc::SeamMethod::Voronoi;
        case Stitching::SeamFinder::DP_COLOR:
            return imgproc::SeamMethod::DpColor;
        case Stitching::SeamFinder::DP_COLOR_GRAD:
            return imgproc::SeamMethod::DpColorGrad;
        case Stitching::SeamFinder::GRAPHCUT_COLOR:
            return imgproc::SeamMethod::GraphCutColor;
        case Stitching::SeamFinder::GRAPHCUT_COLOR_GRAD:
            return imgproc::SeamMethod::GraphCutColorGrad;
    }
    return imgproc::SeamMethod::GraphCutColor;
}

inline float blendWidth(const imgproc::Size& panoSize) {  // As in OpenCV stitching_detailed sample
    return std::sqrt(static_cast<float>(panoSize.width * panoSize.height)) * BLEND_STRENGTH / 100.0f;
}

inline int blenderBands(const imgproc::Size& panoSizeHint) {
    const float blendWidth = stitching::blendWidth(panoSizeHint);
    if(blendWidth < 1.0f) return 0;
    const int numBands = static_cast<int>(std::ceil(std::log(static_cast<double>(blendWidth)) / std::log(2.0)) - 1.0);
    return std::max(1, numBands);
}

inline imgproc::Image cloneImage(const imgproc::ConstImageView& src) {
    imgproc::Image copy(src.width(), src.height(), src.elem(), src.channels());
    imgproc::copy(src, copy.view());
    return copy;
}

inline imgproc::ConstImageView toBgr(const imgproc::ConstImageView& image, imgproc::Image& scratch) {
    if(image.channels() == 3) return image;
    const auto bgr = imgproc::ensureImage(scratch, image.width(), image.height(), imgproc::Elem::U8, 3);
    imgproc::grayToBgr(image, bgr);
    return bgr;
}

inline imgproc::Image filledImage(int width, int height, imgproc::Elem elem, int channels, double value) {
    imgproc::Image image(width, height, elem, channels);
    imgproc::setTo(image.view(), {value, value, value, value});
    return image;
}

}  // namespace stitching
}  // namespace utilities
}  // namespace dai
