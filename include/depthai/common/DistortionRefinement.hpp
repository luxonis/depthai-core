#pragma once

#include <array>
#include <vector>

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * Refines the OpenCV model (intrinsic matrix and distortion) of one camera with the lens error that model leaves over.
 * The OpenCV model projects a point to the pixel p; the refinement moves p to the pixel where the point really is:
 * raw = K * (u + d(u)) with u = K^-1 * p, where K is the intrinsic matrix of the image and d(u) is a uniform cubic
 * B-spline over an nx x ny grid of control points. u and d(u) are normalized image coordinates, so one refinement serves
 * every scaled or cropped image of the camera.
 * Control point (i, j), i = 0 .. nx - 1, j = 0 .. ny - 1, sits at x = xMin + (i - 1) * (xMax - xMin) / (nx - 3) and
 * y = yMin + (j - 1) * (yMax - yMin) / (ny - 3): points 1 and nx - 2 sit on xMin and xMax, points 0 and nx - 1 one
 * spacing outside. Outside gridBounds, d(u) is the value at the nearest point of gridBounds.
 * The refinement belongs to the OpenCV model it was fitted against; refit it when that model changes.
 * Use dai::utility::applyDistortionRefinement to evaluate it.
 */
struct DistortionRefinement {
    /// Control point grid size, 4 to 128 in each direction
    int nx = 0, ny = 0;
    /// xMin, yMin, xMax, yMax of the area the refinement covers, in normalized image coordinates
    std::array<double, 4> gridBounds{};
    /// (x, y) shift at each of the nx * ny control points in normalized image coordinates, x varying fastest: 2 * nx * ny values
    std::vector<double> controlPoints;

    DEPTHAI_SERIALIZE_DECL(DistortionRefinement, nx, ny, gridBounds, controlPoints);
};
}  // namespace dai
