#pragma once

#include <opencv2/core.hpp>
#include <opencv2/stitching/detail/motion_estimators.hpp>
#include <optional>
#include <vector>

#include "FixedBlender.hpp"
#include "depthai/pipeline/node/Stitching.hpp"

namespace dai {
namespace utilities {

using node::Stitching;

class FixedPanoramaCompositor {
   public:
    enum class Composition { BLENDED, DIRECT };

    struct Ground {                 // Plane out to wallDistance from the eye, a vertical wall beyond; panorama frame, centimeters
        cv::Vec3d point;            ///< A point on the ground
        cv::Vec3d up;               ///< Unit normal of the ground, on the side of the cameras
        double wallDistance = 0.0;  ///< Horizontal distance from the eye to the wall, beyond every camera
        cv::Vec3d eye;              ///< Center the panorama is seen from
    };

    struct Config {
        CameraModel cameraModel = CameraModel::Equirectangular;
        Stitching::SeamFinder seamFinder = Stitching::SeamFinder::GRAPHCUT_COLOR;
        double compositingResolution = -1.0;
        double seamEstimationResolution = 0.1;
        Composition composition = Composition::BLENDED;
        std::optional<Ground> ground;  // Projects onto the ground using the camera centers; without it they share one center
    };

    void setConfig(const Config& config);
    void reset();
    bool isPrepared() const;

    static cv::Rect groundRoi(CameraModel model, double scale, const Ground& ground, const cv::detail::CameraParams& camera, const cv::Size& imageSize);

    void prepare(const std::vector<cv::Mat>& images, const std::vector<cv::detail::CameraParams>& cameras, double registrationScale);

    cv::Mat compose(const std::vector<cv::Mat>& images);

    cv::Size getCanvasSize() const;

    cv::Rect getCanvas() const;  // In warper coordinates; its top-left is panorama pixel (0, 0)

    double getWarperScale() const;  // Radius of the projection surface in pixels

    cv::Mat getSourceMask(size_t sourceIndex) const;

   private:
    struct Source {
        cv::Size inputSize;
        cv::Size composeInputSize;
        cv::Rect roi;
        cv::Mat seamMask;
    };

    std::vector<cv::Mat> composeInputs(const std::vector<cv::Mat>& images) const;

    Config config;
    bool prepared = false;
    double composeScale = 1.0;
    double warperScale = 0.0;
    cv::Rect canvas;
    std::vector<Source> sources;
    FixedBlender blender;
};

}  // namespace utilities
}  // namespace dai
