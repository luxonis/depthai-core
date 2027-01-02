#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "FixedBlender.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/node/Stitching.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace utilities {

using node::Stitching;

class PlanarStitcher {  // Inputs must share one origin socket; geometry is built from the first group, reset() rebuilds
   public:
    struct Config {
        std::optional<Stitching::Plane> plane;
        std::optional<Stitching::VirtualCamera> view;
        uint32_t maxViewWidth = 1920;
        uint32_t maxViewHeight = 1920;
        float maxRange = 1000.0f;        // Centimeters from a camera center; the plane is not painted beyond
        float minIncidenceAngle = 5.0f;  // Degrees between a camera ray and the plane
        Stitching::SeamFinder seamFinder = Stitching::SeamFinder::GRAPHCUT_COLOR;
    };

    void setConfig(const Config& config);

    void reset();

    bool isPrepared() const;

    void prepare(const std::vector<ImgTransformation>& transformations);

    void validateTransformations(const std::vector<ImgTransformation>& transformations) const;

    void compose(const std::vector<imgproc::ConstImageView>& images, const imgproc::ImageView& dst);

    const Stitching::VirtualCamera& getResolvedView() const;

    CameraBoardSocket getOrigin() const;

   private:
    struct Source {
        size_t index = 0;
        imgproc::FixedMap map;
        imgproc::Image mask;
        imgproc::RectI roi;
        imgproc::Size imageSize;
    };

    struct SourcePose {  // In the reference frame, in centimeters
        imgproc::Mat3 rotation;
        detail::Vec3 center;
    };

    Stitching::VirtualCamera computeView(const std::vector<ImgTransformation>& transformations, const std::vector<SourcePose>& poses) const;

    Config config;

    bool prepared = false;
    bool compositingPrepared = false;
    size_t numInputs = 0;
    std::vector<ImgTransformation> preparedTransformations;
    CameraBoardSocket origin = CameraBoardSocket::AUTO;
    Stitching::VirtualCamera view;
    detail::Vec3 planePoint{};  // Reference frame, centimeters; the normal is a unit vector
    detail::Vec3 planeNormal{};
    std::vector<Source> sources;
    FixedBlender blender;
};

}  // namespace utilities
}  // namespace dai
