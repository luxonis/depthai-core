#pragma once

#include <optional>
#include <vector>

#include "FixedBlender.hpp"
#include "depthai/pipeline/node/Stitching.hpp"
#include "imgproc/Estimate.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace utilities {

using node::Stitching;

class FixedPanoramaCompositor {
   public:
    enum class Composition { BLENDED, DIRECT };

    struct Ground {                 // Plane out to wallDistance from the eye, a vertical wall beyond; panorama frame, centimeters
        detail::Vec3 point{};       ///< A point on the ground
        detail::Vec3 up{};          ///< Unit normal of the ground, on the side of the cameras
        double wallDistance = 0.0;  ///< Horizontal distance from the eye to the wall, beyond every camera
        detail::Vec3 eye{};         ///< Center the panorama is seen from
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

    static imgproc::RectI groundRoi(CameraModel model, double scale, const Ground& ground, const imgproc::CameraParams& camera, const imgproc::Size& imageSize);

    void prepare(const std::vector<imgproc::ConstImageView>& images, const std::vector<imgproc::CameraParams>& cameras, double registrationScale);

    void compose(const std::vector<imgproc::ConstImageView>& images, const imgproc::ImageView& dst);

    imgproc::Size getCanvasSize() const;

    imgproc::RectI getCanvas() const;  // In warper coordinates; its top-left is panorama pixel (0, 0)

    double getWarperScale() const;  // Radius of the projection surface in pixels

    void getSourceMask(size_t sourceIndex, const imgproc::ImageView& dst) const;

   private:
    struct Source {
        imgproc::Size inputSize;
        imgproc::Size composeInputSize;
        imgproc::RectI roi;
        imgproc::Image seamMask;
    };

    std::vector<imgproc::ConstImageView> composeInputs(const std::vector<imgproc::ConstImageView>& images) const;

    Config config;
    bool prepared = false;
    double composeScale = 1.0;
    double warperScale = 0.0;
    imgproc::RectI canvas;
    std::vector<Source> sources;
    FixedBlender blender;
};

}  // namespace utilities
}  // namespace dai
