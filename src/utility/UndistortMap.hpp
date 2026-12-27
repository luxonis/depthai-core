#pragma once

#include <array>
#include <optional>
#include <vector>

#include "depthai/common/DistortionRefinement.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"
#include "imgproc/Remap.hpp"

namespace dai {
namespace impl {

void refineMaps(const DistortionRefinement& refinement,
                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                const imgproc::ImageView& mapX,
                const imgproc::ImageView& mapY);

imgproc::UndistortParams undistortParams(const std::array<float, 9>& cameraMatrix,
                                         const std::array<float, 9>& newCameraMatrix,
                                         const std::vector<float>& distCoeffs,
                                         float scale);

void initUndistortMap(const imgproc::UndistortParams& params,
                      const DistortionRefinement* refinement,
                      const imgproc::ImageView& xy,
                      const imgproc::ImageView& frac);

std::optional<imgproc::RectI> windowOfFrame(const imgproc::UndistortParams& params, imgproc::Size frame, imgproc::Size crop);

class FrameUndistortMap {
   public:
    FrameUndistortMap(const imgproc::ImageView& xy, const imgproc::ImageView& frac);
    imgproc::FixedMapView window(const imgproc::UndistortParams& params, const DistortionRefinement* refinement, const imgproc::RectI& window);

   private:
    imgproc::ImageView xy, frac;
    std::vector<bool> filledTiles;
};

}  // namespace impl
}  // namespace dai
