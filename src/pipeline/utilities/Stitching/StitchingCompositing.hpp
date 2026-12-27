#pragma once

#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>
#include <opencv2/stitching/detail/blenders.hpp>
#include <opencv2/stitching/detail/exposure_compensate.hpp>
#include <opencv2/stitching/detail/matchers.hpp>
#include <opencv2/stitching/detail/motion_estimators.hpp>
#include <opencv2/stitching/detail/seam_finders.hpp>
#include <opencv2/stitching/warpers.hpp>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/node/Stitching.hpp"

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

inline cv::Ptr<cv::Feature2D> createFeaturesFinder() {
    return cv::ORB::create(ORB_FEATURE_BUDGET);
}

inline cv::Ptr<cv::detail::FeaturesMatcher> createFeaturesMatcher() {
    return cv::makePtr<cv::detail::BestOf2NearestMatcher>(false, MATCH_CONFIDENCE);
}

inline cv::Ptr<cv::detail::Estimator> createEstimator() {
    return cv::makePtr<cv::detail::HomographyBasedEstimator>();
}

inline cv::Ptr<cv::detail::BundleAdjusterBase> createBundleAdjuster() {
    return cv::makePtr<cv::detail::BundleAdjusterRay>();
}

class SphericalWarper : public cv::detail::SphericalWarper {  // OpenCV before 5.2 extends the output to the wrong pole of the sphere (opencv/opencv#31605)
   public:
    using cv::detail::SphericalWarper::SphericalWarper;

   protected:
    void detectResultRoi(cv::Size size, cv::Point& topLeft, cv::Point& bottomRight) override {
        detectResultRoiByBorder(size, topLeft, bottomRight);
        for(const float pole : {0.0f, static_cast<float>(CV_PI) * projector_.scale}) {
            cv::Point2f pixel;
            projector_.mapBackward(0.0f, pole, pixel.x, pixel.y);
            if(!cv::Rect2f(cv::Point2f(), cv::Size2f(size)).contains(pixel)) continue;
            topLeft.y = std::min(topLeft.y, static_cast<int>(pole));
            bottomRight.y = std::max(bottomRight.y, static_cast<int>(pole));
        }
    }
};

class SphericalWarperCreator : public cv::WarperCreator {
   public:
    cv::Ptr<cv::detail::RotationWarper> create(float scale) const override {
        return cv::makePtr<SphericalWarper>(scale);
    }
};

inline cv::Ptr<cv::WarperCreator> createWarper(CameraModel model) {  // Fisheye/RadialDivision have no projection surface (only pinhole distortion)
    switch(model) {
        case CameraModel::Equirectangular:
            return cv::makePtr<SphericalWarperCreator>();
        case CameraModel::Perspective:
            return cv::makePtr<cv::PlaneWarper>();
        case CameraModel::Cylindrical:
            return cv::makePtr<cv::CylindricalWarper>();
        case CameraModel::Fisheye:
        case CameraModel::RadialDivision:
            break;
    }
    throw std::invalid_argument(std::string("Stitching cannot warp onto the ") + std::string(toString(model)) + " camera model");
}

inline cv::Ptr<cv::detail::SeamFinder> createSeamFinder(Stitching::SeamFinder finder) {
    switch(finder) {
        case Stitching::SeamFinder::NONE:
            return cv::makePtr<cv::detail::NoSeamFinder>();
        case Stitching::SeamFinder::VORONOI:
            return cv::makePtr<cv::detail::VoronoiSeamFinder>();
        case Stitching::SeamFinder::DP_COLOR:
            return cv::makePtr<cv::detail::DpSeamFinder>(cv::detail::DpSeamFinder::COLOR);
        case Stitching::SeamFinder::DP_COLOR_GRAD:
            return cv::makePtr<cv::detail::DpSeamFinder>(cv::detail::DpSeamFinder::COLOR_GRAD);
        case Stitching::SeamFinder::GRAPHCUT_COLOR:
            return cv::makePtr<cv::detail::GraphCutSeamFinder>(cv::detail::GraphCutSeamFinderBase::COST_COLOR);
        case Stitching::SeamFinder::GRAPHCUT_COLOR_GRAD:
            return cv::makePtr<cv::detail::GraphCutSeamFinder>(cv::detail::GraphCutSeamFinderBase::COST_COLOR_GRAD);
    }
    return cv::makePtr<cv::detail::GraphCutSeamFinder>(cv::detail::GraphCutSeamFinderBase::COST_COLOR);
}

inline float blendWidth(const cv::Size& panoSize) {  // As in OpenCV stitching_detailed sample
    return std::sqrt(static_cast<float>(panoSize.area())) * BLEND_STRENGTH / 100.0f;
}

inline cv::Ptr<cv::detail::Blender> createBlender(const cv::Size& panoSizeHint) {
    const float blendWidth = stitching::blendWidth(panoSizeHint);
    if(blendWidth < 1.0f) {
        return cv::detail::Blender::createDefault(cv::detail::Blender::NO, false);
    }
    auto multiBand = cv::makePtr<cv::detail::MultiBandBlender>();
    const int numBands = static_cast<int>(std::ceil(std::log(static_cast<double>(blendWidth)) / std::log(2.0)) - 1.0);
    multiBand->setNumBands(std::max(1, numBands));
    return multiBand;
}

}  // namespace stitching
}  // namespace utilities
}  // namespace dai
