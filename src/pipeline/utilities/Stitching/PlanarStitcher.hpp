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
        std::optional<Stitching::Plane> plane;         // Required
        std::optional<Stitching::VirtualCamera> view;  // Computed from the views when not set
        uint32_t maxViewWidth = 1920;                  // Of a computed view only, in pixels
        uint32_t maxViewHeight = 1920;
        float maxRange = 1000.0f;        // Centimeters from a camera center; the plane is not painted beyond
        float minIncidenceAngle = 5.0f;  // Degrees between a camera ray and the plane
        Stitching::SeamFinder seamFinder = Stitching::SeamFinder::GRAPHCUT_COLOR;
    };

    void setConfig(const Config& config);  // Drops everything built from the previous config
    const Config& getConfig() const;

    void reset();

    bool isPrepared() const;

    void prepare(const std::vector<ImgTransformation>& transformations);  // Throws runtime_error if inputs are inconsistent or none sees the plane

    void validateTransformations(const std::vector<ImgTransformation>& transformations) const;

    void compose(const std::vector<imgproc::ConstImageView>& images,
                 const imgproc::ImageView& dst);  // Images in prepare() order, also ones that miss the plane; dst: BGR of the view size

    const Stitching::VirtualCamera& getResolvedView() const;  // Valid after prepare()

    CameraBoardSocket getOrigin() const;  // Frame of the plane, view and extrinsics; valid after prepare()

   private:
    struct Source {
        size_t index = 0;
        imgproc::FixedMap map;  // Fixed-point map of roi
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
    size_t numInputs = 0;  // Includes inputs that do not see the plane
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
