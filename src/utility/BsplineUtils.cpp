#include "utility/BsplineUtils.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dai {
namespace utility {
namespace {

void require(bool condition, const char* message) {
    if(!condition) throw std::invalid_argument(message);
}

std::array<double, 4> cubicBasis(double t) {
    const double t2 = t * t, t3 = t2 * t;
    return {{(1 - 3 * t + 3 * t2 - t3) / 6, (4 - 6 * t2 + 3 * t3) / 6, (1 + 3 * t + 3 * t2 - 3 * t3) / 6, t3 / 6}};
}

std::array<double, 4> cubicBasisDerivative(double t) {
    const double t2 = t * t;
    return {{(-3 + 6 * t - 3 * t2) / 6, (-12 * t + 9 * t2) / 6, (3 + 6 * t - 9 * t2) / 6, 3 * t2 / 6}};
}

// Pixel of the stereographic point u, and its 2x2 Jacobian d(pixel)/d(u) if jacobian is set
std::array<double, 2> pixelOf(const BsplineCameraCalibration& c, double ux, double uy, std::array<double, 4>* jacobian) {
    constexpr double pi = 3.14159265358979323846;  // M_PI is not standard (MSVC)
    const double density = (c.nx - 3) / (4 * std::tan(c.fovXDegrees * pi / 720));
    const double ix = ux * density + (c.nx - 1) / 2.0, iy = uy * density + (c.ny - 1) / 2.0;
    require(std::isfinite(ix) && std::isfinite(iy), "Nonfinite spline grid coordinate");
    // Clamp as double first, so that very large rays cannot overflow int
    const int x0 = static_cast<int>(std::clamp(ix, 1.0, double(c.nx - 3)));
    const int y0 = static_cast<int>(std::clamp(iy, 1.0, double(c.ny - 3)));
    const auto bx = cubicBasis(ix - x0), by = cubicBasis(iy - y0);
    const auto dbx = cubicBasisDerivative(ix - x0), dby = cubicBasisDerivative(iy - y0);
    std::array<double, 2> delta{{0, 0}};
    std::array<double, 4> dDelta{{0, 0, 0, 0}};  // d(delta_axis)/d(ux), d(delta_axis)/d(uy) for axis x, y
    for(int y = 0; y < 4; ++y) {
        for(int x = 0; x < 4; ++x) {
            for(int axis = 0; axis < 2; ++axis) {
                const double control = c.controlPoints[2 * ((y0 - 1 + y) * c.nx + x0 - 1 + x) + axis];
                delta[axis] += by[y] * bx[x] * control;
                dDelta[2 * axis] += by[y] * dbx[x] * control * density;
                dDelta[2 * axis + 1] += dby[y] * bx[x] * control * density;
            }
        }
    }
    const auto [fx, fy, cx, cy] = c.intrinsics;
    if(jacobian) *jacobian = {{fx * (1 + dDelta[0]), fx * dDelta[1], fy * dDelta[2], fy * (1 + dDelta[3])}};
    return {{fx * (ux + delta[0]) + cx, fy * (uy + delta[1]) + cy}};
}

void validateModel(const BsplineCameraCalibration& lens) {
    require(lens.nx >= 4 && lens.ny >= 4 && lens.nx <= 128 && lens.ny <= 128 && std::isfinite(lens.fovXDegrees) && lens.fovXDegrees > 0
                && lens.fovXDegrees < 180 && lens.controlPoints.size() == 2 * static_cast<size_t>(lens.nx) * lens.ny,
            "Invalid cubic splined-stereographic dimensions/FOV/control point count");
    const auto finite = [](double v) { return std::isfinite(v); };
    require(std::all_of(lens.intrinsics.begin(), lens.intrinsics.end(), finite) && std::all_of(lens.controlPoints.begin(), lens.controlPoints.end(), finite),
            "Nonfinite spline parameters");
    require(lens.intrinsics[0] > 0 && lens.intrinsics[1] > 0, "Nonpositive spline focal length");
}

BsplineCameraCalibration modelOf(const std::array<double, 4>& intrinsics, const std::vector<double>& controlPoints, int nx, int ny, double fovXDegrees) {
    BsplineCameraCalibration lens;
    lens.nx = nx;
    lens.ny = ny;
    lens.fovXDegrees = fovXDegrees;
    lens.intrinsics = intrinsics;
    lens.controlPoints = controlPoints;
    validateModel(lens);
    return lens;
}

}  // namespace

void validateBspline(const BsplineCameraCalibration& lens) {
    require(lens.width > 0 && lens.height > 0, "Invalid cubic splined-stereographic resolution");
    validateModel(lens);
}

std::array<double, 2> projectBspline(const BsplineCameraCalibration& lens, const std::array<double, 3>& ray) {
    const double denominator = std::hypot(std::hypot(ray[0], ray[1]), ray[2]) + ray[2];
    require(std::isfinite(denominator) && denominator > 0, "Invalid spline projection ray");
    return pixelOf(lens, 2 * ray[0] / denominator, 2 * ray[1] / denominator, nullptr);
}

std::array<double, 3> unprojectBspline(const BsplineCameraCalibration& lens, const std::array<double, 2>& pixel) {
    // Newton on pixelOf(u) = pixel from the uncorrected stereographic point. The step is halved while it does not
    // reduce the error, which keeps it converging where the spline extrapolates (image corners of wide lenses).
    double ux = (pixel[0] - lens.intrinsics[2]) / lens.intrinsics[0], uy = (pixel[1] - lens.intrinsics[3]) / lens.intrinsics[1];
    std::array<double, 4> j;
    auto p = pixelOf(lens, ux, uy, &j);
    double ex = p[0] - pixel[0], ey = p[1] - pixel[1], error = ex * ex + ey * ey;
    for(int iteration = 0; iteration < 50 && error >= 1e-12; ++iteration) {
        const double det = j[0] * j[3] - j[1] * j[2];
        if(!(std::abs(det) > 0)) break;
        const double dx = (j[3] * ex - j[1] * ey) / det, dy = (-j[2] * ex + j[0] * ey) / det;
        double step = 1;
        bool improved = false;
        for(int halving = 0; halving < 30 && !improved; ++halving, step /= 2) {
            std::array<double, 4> jNext;
            const auto next = pixelOf(lens, ux - step * dx, uy - step * dy, &jNext);
            const double nextEx = next[0] - pixel[0], nextEy = next[1] - pixel[1];
            const double nextError = nextEx * nextEx + nextEy * nextEy;
            if(nextError < error) {
                ux -= step * dx;
                uy -= step * dy;
                ex = nextEx;
                ey = nextEy;
                error = nextError;
                j = jNext;
                improved = true;
            }
        }
        if(!improved) break;
    }
    if(error >= 1e-12) return {{std::nan(""), std::nan(""), std::nan("")}};
    // Inverse stereographic projection to a unit ray
    const double s = (ux * ux + uy * uy) / 4;
    return {{ux / (1 + s), uy / (1 + s), (1 - s) / (1 + s)}};
}

BsplineCameraCalibration scaleBspline(const BsplineCameraCalibration& lens, int width, int height, std::array<double, 2> scale, std::array<double, 2> offset) {
    // pixel = f * (u + delta(u)) + c, so a scale and shift of the pixel only changes f and c
    auto result = lens;
    result.width = width;
    result.height = height;
    result.intrinsics = {
        lens.intrinsics[0] * scale[0], lens.intrinsics[1] * scale[1], lens.intrinsics[2] * scale[0] + offset[0], lens.intrinsics[3] * scale[1] + offset[1]};
    return result;
}

std::vector<std::array<double, 2>> projectPointsBspline(const std::vector<std::array<double, 3>>& points,
                                                        const std::array<double, 4>& intrinsics,
                                                        const std::vector<double>& controlPoints,
                                                        int nx,
                                                        int ny,
                                                        double fovXDegrees) {
    const auto lens = modelOf(intrinsics, controlPoints, nx, ny, fovXDegrees);
    std::vector<std::array<double, 2>> pixels;
    pixels.reserve(points.size());
    for(const auto& point : points) pixels.push_back(projectBspline(lens, point));
    return pixels;
}

std::vector<std::array<double, 3>> unprojectPointsBspline(const std::vector<std::array<double, 2>>& pixels,
                                                          const std::array<double, 4>& intrinsics,
                                                          const std::vector<double>& controlPoints,
                                                          int nx,
                                                          int ny,
                                                          double fovXDegrees) {
    const auto lens = modelOf(intrinsics, controlPoints, nx, ny, fovXDegrees);
    std::vector<std::array<double, 3>> rays;
    rays.reserve(pixels.size());
    for(const auto& pixel : pixels) rays.push_back(unprojectBspline(lens, pixel));
    return rays;
}

}  // namespace utility
}  // namespace dai
