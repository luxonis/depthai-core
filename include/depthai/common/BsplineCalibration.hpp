#pragma once

#include <array>
#include <vector>

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * B-spline correction on top of the OpenCV model (intrinsic matrix and distortion) of one camera. The OpenCV model
 * projects a point to the pixel p; the correction moves p to the pixel where the point really is:
 * raw = K * (u + d(u)) with u = K^-1 * p, where K is the intrinsic matrix of the image and d(u) is a cubic B-spline over
 * an nx x ny grid of control points that spans gridBounds. u and d(u) are normalized image coordinates, so one
 * correction serves every scaled or cropped image of the camera. The correction belongs to the OpenCV model it was
 * fitted against; refit it when that model changes.
 * Use dai::utility::correctPointsBspline to evaluate it.
 */
struct BsplineCameraCalibration {
    /// Resolution the correction was fitted at
    int width = 0, height = 0;
    /// Control point grid size
    int nx = 0, ny = 0;
    /// xMin, yMin, xMax, yMax of the area the control point grid spans, in normalized image coordinates
    std::array<double, 4> gridBounds{};
    /// (x, y) correction of each of the nx * ny control points in normalized image coordinates, x varying fastest: 2 * nx * ny values
    std::vector<double> controlPoints;

    DEPTHAI_SERIALIZE_DECL(BsplineCameraCalibration, width, height, nx, ny, gridBounds, controlPoints);
};
}  // namespace dai
