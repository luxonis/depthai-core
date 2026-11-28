#pragma once

#include <array>
#include <vector>

namespace dai {
namespace utility {

/**
 * Project points in camera coordinates to pixels with a B-spline lens model (see BsplineCameraCalibration). Points
 * outside the control point grid use the extrapolated spline.
 *
 * @param points (x, y, z) points in camera coordinates
 * @param intrinsics fx, fy, cx, cy of the stereographic core, in pixels
 * @param controlPoints (x, y) correction of each of the nx * ny control points, x varying fastest
 * @param nx Control point grid width
 * @param ny Control point grid height
 * @param fovXDegrees Horizontal field of view the control point grid spans
 * @return (x, y) pixel of each point
 */
std::vector<std::array<double, 2>> projectPointsBspline(const std::vector<std::array<double, 3>>& points,
                                                        const std::array<double, 4>& intrinsics,
                                                        const std::vector<double>& controlPoints,
                                                        int nx,
                                                        int ny,
                                                        double fovXDegrees);

/**
 * Unproject pixels to unit rays in camera coordinates with a B-spline lens model, the inverse of projectPointsBspline.
 * The ray of a pixel that does not converge to 1e-6 px is NaN.
 *
 * @param pixels (x, y) pixels
 * @param intrinsics fx, fy, cx, cy of the stereographic core, in pixels
 * @param controlPoints (x, y) correction of each of the nx * ny control points, x varying fastest
 * @param nx Control point grid width
 * @param ny Control point grid height
 * @param fovXDegrees Horizontal field of view the control point grid spans
 * @return (x, y, z) unit ray of each pixel
 */
std::vector<std::array<double, 3>> unprojectPointsBspline(const std::vector<std::array<double, 2>>& pixels,
                                                          const std::array<double, 4>& intrinsics,
                                                          const std::vector<double>& controlPoints,
                                                          int nx,
                                                          int ny,
                                                          double fovXDegrees);

}  // namespace utility
}  // namespace dai
