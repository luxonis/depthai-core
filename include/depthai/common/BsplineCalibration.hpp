#pragma once

#include <array>
#include <vector>

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * B-spline lens model of one camera, fitted at the native resolution width x height. A point p = (x, y, z) in camera
 * coordinates projects to the pixel f * (u + d(u)) + c, where u = 2 * (x, y) / (|p| + z) is its stereographic projection
 * and d(u) is a cubic B-spline correction over an nx x ny grid of control points spanning fovXDegrees. It describes
 * only the lens; the camera's position comes from the extrinsics of the calibration, as for the OpenCV model.
 * Use dai::utility::projectPointsBspline and unprojectPointsBspline to evaluate it.
 */
struct BsplineCameraCalibration {
    int width = 0, height = 0;
    /// Control point grid size
    int nx = 0, ny = 0;
    /// Horizontal field of view the control point grid spans
    double fovXDegrees = 0;
    /// fx, fy, cx, cy of the stereographic core, in pixels. Not the OpenCV intrinsic matrix.
    std::array<double, 4> intrinsics{};
    /// (x, y) correction of each of the nx * ny control points, x varying fastest: 2 * nx * ny values
    std::vector<double> controlPoints;

    DEPTHAI_SERIALIZE_DECL(BsplineCameraCalibration, width, height, nx, ny, fovXDegrees, intrinsics, controlPoints);
};
}  // namespace dai
