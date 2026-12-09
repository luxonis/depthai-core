#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include "depthai/common/CameraModel.hpp"

namespace dai {
namespace node {
namespace fusion {

/// One depth stream as the fusion sees it: its depth image, camera model and pose in the target coordinate system.
struct View {
    const uint8_t* depth = nullptr;  // Raw uint16 depth, row-major; only `> 0` (valid) is read
    unsigned width = 0, height = 0;
    float fx = 0.f, fy = 0.f, cx = 0.f, cy = 0.f;
    CameraModel model = CameraModel::Perspective;
    std::vector<float> distortion;
    float minX = 0.f, maxX = 0.f, minY = 0.f, maxY = 0.f;  // Undistorted x/z, y/z range of the image: distortion models fold back outside it
    std::array<std::array<float, 4>, 3> toTarget{};        // Camera -> target, [R | t], translation in the output length unit
    float relativeNoise = 0.01f;                           // Depth sigma as a fraction of the depth
};

/**
 * Cross-view consensus fusion of organized point clouds.
 *
 * `dense[i]` holds width*height points of view i in the target coordinate system (invalid pixels are any
 * value; validity is read from the depth image). Returns, per view, its kept points, compacted, each with the
 * attributes (color) it had:
 *  - points near a depth discontinuity of their own view (possible flying pixels) are dropped;
 *  - each other view the point projects into is checked along that view's ray: if the other view measures
 *    clearly farther (more than 3 combined sigmas) at a pixel that is not on a discontinuity, it looks through
 *    the point and the point is dropped; if it measures the same surface within 3 sigmas, its point is averaged
 *    in with inverse-variance weights (also from discontinuity pixels: a mixed pixel rarely lands on the surface);
 *    otherwise (occluded there, or no depth) the point is kept as it is.
 * Sigma of a pixel is relativeNoise * depth / max(cos(incidence), 0.25).
 *
 * A surface seen by k views keeps k points, one per view; each is that view's point refined by its nearest
 * pixels in the other views.
 */
template <typename PointT>
std::vector<std::vector<PointT>> fuse(const std::vector<View>& views, const std::vector<const std::vector<PointT>*>& dense);

}  // namespace fusion
}  // namespace node
}  // namespace dai
