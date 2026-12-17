#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace dai {
namespace impl {

constexpr int UNDISTORTION_MAX_ITERATIONS = 30;

struct RectificationBounds {
    std::array<double, 4> inner;
    std::array<double, 4> outer;
};

/// A non-finite intrinsic or distortion coefficient gives all-NaN remap maps, which remap as a black image without any error.
inline void requireFiniteCalibration(const std::array<std::array<float, 3>, 3>& camera, const std::vector<float>& distortion) {
    const bool finiteCamera = std::all_of(camera.begin(), camera.end(), [](const std::array<float, 3>& row) {
        return std::all_of(row.begin(), row.end(), [](float value) { return std::isfinite(value); });
    });
    if(!finiteCamera) throw std::invalid_argument("Rectification intrinsics must be finite");
    if(!std::all_of(distortion.begin(), distortion.end(), [](float value) { return std::isfinite(value); })) {
        throw std::invalid_argument("Rectification distortion coefficients must be finite");
    }
}

/**
 * Inverse of the perspective distortion (radial, tangential and thin prism) for one normalized point, without OpenCV.
 * A fixed-point iteration, as in cv::undistortPoints, with UNDISTORTION_MAX_ITERATIONS steps. It returns the iterate with
 * the smallest reprojection error, so that an iteration that diverges still gives a finite point.
 * @param d OpenCV coefficients k1, k2, p1, p2, k3, k4, k5, k6, s1, s2, s3, s4, tauX, tauY (the tilt is not applied here)
 * @param x0 Distorted normalized x, after the tilt is removed
 * @param y0 Distorted normalized y, after the tilt is removed
 * @param fx Focal length that weighs the x error, in pixels
 * @param fy Focal length that weighs the y error, in pixels
 * @return The undistorted point; empty when the radial factor is negative before any iterate has an error
 */
inline std::optional<std::array<double, 2>> undistortNormalizedPoint(const std::array<double, 14>& d, double x0, double y0, double fx, double fy) {
    double x = x0, y = y0, bestX = x0, bestY = y0;
    double bestError = std::numeric_limits<double>::infinity();
    for(int iteration = 0; iteration <= UNDISTORTION_MAX_ITERATIONS; ++iteration) {
        const double r2 = x * x + y * y;
        const double inverseRadial = (1 + ((d[7] * r2 + d[6]) * r2 + d[5]) * r2) / (1 + ((d[4] * r2 + d[1]) * r2 + d[0]) * r2);
        if(inverseRadial < 0) {
            if(!std::isfinite(bestError)) return std::nullopt;
            break;
        }
        const double dx = 2 * d[2] * x * y + d[3] * (r2 + 2 * x * x) + d[8] * r2 + d[9] * r2 * r2;
        const double dy = d[2] * (r2 + 2 * y * y) + 2 * d[3] * x * y + d[10] * r2 + d[11] * r2 * r2;
        const double errorX = (x / inverseRadial + dx - x0) * fx;
        const double errorY = (y / inverseRadial + dy - y0) * fy;
        const double error = errorX * errorX + errorY * errorY;
        if(!std::isfinite(error)) break;
        if(error < bestError) {
            bestError = error;
            bestX = x;
            bestY = y;
        }
        if(iteration == UNDISTORTION_MAX_ITERATIONS) break;
        x = (x0 - dx) * inverseRadial;
        y = (y0 - dy) * inverseRadial;
    }
    return std::array<double, 2>{bestX, bestY};
}

/**
 * Largest undistorted radius at which the radial distortion model is still usable.
 * The model is a fitted ratio of polynomials. Past the view of the lens it can fold back or reach a pole, and then a
 * direction that the lens never saw maps into the image. The limit is the radius where the distorted radius stops growing
 * or becomes larger than 10.
 * @param d OpenCV coefficients k1, k2, p1, p2, k3, k4, k5, k6, ...
 * @return Radius on the normalized image plane, greater than 0 and at most 10 (84 degrees from the optical axis)
 */
inline double radialDistortionLimit(const std::array<double, 14>& d) {
    constexpr double MAX_RADIUS = 10.0;
    constexpr int STEPS = 10000;
    double limit = MAX_RADIUS / STEPS, previous = 0;
    for(int step = 1; step <= STEPS; ++step) {
        const double r = MAX_RADIUS * step / STEPS;
        const double r2 = r * r;
        const double distorted = r * (1 + ((d[4] * r2 + d[1]) * r2 + d[0]) * r2) / (1 + ((d[7] * r2 + d[6]) * r2 + d[5]) * r2);
        if(distorted <= previous || distorted > MAX_RADIUS) break;
        previous = distorted;
        limit = r;
    }
    return limit;
}

/// Mirrors each axis of a camera matrix for which the image has a negative focal length. Maps the matrix of a flipped image to the upright one and back.
inline std::array<std::array<float, 3>, 3> flipCameraMatrix(std::array<std::array<float, 3>, 3> camera,
                                                            const std::array<std::array<float, 3>, 3>& image,
                                                            int width,
                                                            int height) {
    const bool mirror = image[0][0] < 0, flip = image[1][1] < 0;
    if(mirror) camera[0] = {-camera[0][0], -camera[0][1], float(width - 1) - camera[0][2]};
    if(flip) camera[1] = {-camera[1][0], -camera[1][1], float(height - 1) - camera[1][2]};
    return camera;
}

/// Keep alpha geometry independent of the OpenCV version used by each backend.
inline RectificationBounds rectificationImageBounds(const std::array<std::array<float, 3>, 3>& imageCamera,
                                                    const std::vector<float>& distortion,
                                                    const std::array<std::array<float, 3>, 3>& rotation,
                                                    int width,
                                                    int height) {
    requireFiniteCalibration(imageCamera, distortion);
    const auto camera = flipCameraMatrix(imageCamera, imageCamera, width, height);
    if(width < 2 || height < 2 || camera[0][0] <= 0 || camera[1][1] <= 0) throw std::invalid_argument("Invalid Rectification alpha geometry");
    std::array<double, 14> d{};
    if(distortion.size() > d.size()) throw std::invalid_argument("Invalid Rectification distortion coefficients");
    std::copy(distortion.begin(), distortion.end(), d.begin());
    const double fx = camera[0][0], fy = camera[1][1];
    const double principalX = camera[0][2], principalY = camera[1][2];

    const double cx = std::cos(d[12]), sx = std::sin(d[12]);
    const double cy = std::cos(d[13]), sy = std::sin(d[13]);

    const double infinity = std::numeric_limits<double>::infinity();
    double ix0 = -infinity, iy0 = -infinity, ix1 = infinity, iy1 = infinity;
    double ox0 = infinity, oy0 = infinity, ox1 = -infinity, oy1 = -infinity;
    constexpr int samples = 65;
    for(int row = 0; row < samples; ++row) {
        for(int col = 0; col < samples; ++col) {
            const double u = (double(col) * (width - 1) / (samples - 1) - principalX) / fx;
            const double v = (double(row) * (height - 1) / (samples - 1) - principalY) / fy;
            const double px = (u - sy * cx) / (cy * cx), py = (v + sx) / (cy * cx);
            const double tx = cy * px + sy;
            const double ty = sy * sx * px + cx * py - cy * sx;
            const double tz = -sy * cx * px + sx * py + cy * cx;
            const double z = tz != 0 ? tz : 1;
            const double x0 = tx / z, y0 = ty / z;
            const std::array<double, 2> distortedPoint{u, v};
            const auto undistorted = undistortNormalizedPoint(d, x0, y0, fx, fy).value_or(distortedPoint);
            double x = undistorted[0], y = undistorted[1];
            const double rx = rotation[0][0] * x + rotation[0][1] * y + rotation[0][2];
            const double ry = rotation[1][0] * x + rotation[1][1] * y + rotation[1][2];
            const double rz = rotation[2][0] * x + rotation[2][1] * y + rotation[2][2];
            if(!std::isfinite(rx) || !std::isfinite(ry) || !std::isfinite(rz) || rz <= 0) {
                throw std::invalid_argument("Rectification alpha field of view crosses the projection plane");
            }
            x = rx / rz;
            y = ry / rz;
            ox0 = std::min(ox0, x);
            oy0 = std::min(oy0, y);
            ox1 = std::max(ox1, x);
            oy1 = std::max(oy1, y);
            if(col == 0) ix0 = std::max(ix0, x);
            if(col == samples - 1) ix1 = std::min(ix1, x);
            if(row == 0) iy0 = std::max(iy0, y);
            if(row == samples - 1) iy1 = std::min(iy1, y);
        }
    }
    return {{ix0, iy0, ix1, iy1}, {ox0, oy0, ox1, oy1}};
}

inline std::array<std::array<float, 3>, 3> rectificationAlphaProjection(const RectificationBounds& bounds, int width, int height, float alpha) {
    if(!std::isfinite(alpha)) throw std::invalid_argument("Invalid Rectification alpha geometry");
    const auto& inner = bounds.inner;
    const auto& outer = bounds.outer;
    const bool useInner = alpha != 1.0F;
    if(outer[2] <= outer[0] || outer[3] <= outer[1] || (useInner && (inner[2] <= inner[0] || inner[3] <= inner[1]))) {
        throw std::invalid_argument("Rectification alpha requires overlapping image bounds");
    }
    const double fx0 = useInner ? (width - 1) / (inner[2] - inner[0]) : 0;
    const double fy0 = useInner ? (height - 1) / (inner[3] - inner[1]) : 0;
    const double fx1 = (width - 1) / (outer[2] - outer[0]);
    const double fy1 = (height - 1) / (outer[3] - outer[1]);
    const double a = alpha;
    const double fx = fx0 * (1 - a) + fx1 * a;
    const double fy = fy0 * (1 - a) + fy1 * a;
    const double cx = -fx0 * inner[0] * (1 - a) - fx1 * outer[0] * a;
    const double cy = -fy0 * inner[1] * (1 - a) - fy1 * outer[1] * a;
    static constexpr double floatMax = std::numeric_limits<float>::max();
    const auto fitsFloat = [](double value) { return std::isfinite(value) && std::abs(value) <= floatMax; };
    if(!fitsFloat(fx) || !fitsFloat(fy) || !fitsFloat(cx) || !fitsFloat(cy) || float(fx) <= 0 || float(fy) <= 0) {
        throw std::invalid_argument("Rectification alpha extrapolation produces a degenerate projection");
    }
    return {{{float(fx), 0, float(cx)}, {0, float(fy), float(cy)}, {0, 0, 1}}};
}

inline std::array<std::array<float, 3>, 3> undistortionAlphaCameraMatrix(
    const std::array<std::array<float, 3>, 3>& camera, const std::vector<float>& distortion, int width, int height, float alpha) {
    const std::array<std::array<float, 3>, 3> identity = {{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const auto upright = rectificationAlphaProjection(rectificationImageBounds(camera, distortion, identity, width, height), width, height, alpha);
    return flipCameraMatrix(upright, camera, width, height);
}

inline std::array<std::array<float, 3>, 3> rectificationAlphaCameraMatrix(const std::array<std::array<float, 3>, 3>& leftCamera,
                                                                          const std::vector<float>& leftDistortion,
                                                                          const std::array<std::array<float, 3>, 3>& leftRotation,
                                                                          int leftWidth,
                                                                          int leftHeight,
                                                                          const std::array<std::array<float, 3>, 3>& rightCamera,
                                                                          const std::vector<float>& rightDistortion,
                                                                          const std::array<std::array<float, 3>, 3>& rightRotation,
                                                                          int rightWidth,
                                                                          int rightHeight,
                                                                          float alpha) {
    if(!std::isfinite(alpha)) throw std::invalid_argument("Invalid Rectification alpha geometry");
    const auto left = rectificationImageBounds(leftCamera, leftDistortion, leftRotation, leftWidth, leftHeight);
    const auto right = rectificationImageBounds(rightCamera, rightDistortion, rightRotation, rightWidth, rightHeight);
    std::array<double, 4> inner{}, outer{};
    for(int i = 0; i < 4; ++i) {
        inner[i] = i < 2 ? std::max(left.inner[i], right.inner[i]) : std::min(left.inner[i], right.inner[i]);
        outer[i] = i < 2 ? std::min(left.outer[i], right.outer[i]) : std::max(left.outer[i], right.outer[i]);
    }
    return flipCameraMatrix(rectificationAlphaProjection({inner, outer}, leftWidth, leftHeight, alpha), leftCamera, leftWidth, leftHeight);
}

}  // namespace impl
}  // namespace dai
