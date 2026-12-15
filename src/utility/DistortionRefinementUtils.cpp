#include "utility/DistortionRefinementUtils.hpp"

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
    const double t2 = t * t;
    const double t3 = t2 * t;
    return {{(1 - 3 * t + 3 * t2 - t3) / 6, (4 - 6 * t2 + 3 * t3) / 6, (1 + 3 * t + 3 * t2 - 3 * t3) / 6, t3 / 6}};
}

std::array<double, 2> refinementDelta(const DistortionRefinement& c, double ux, double uy) {
    const double ix = 1
                      + (std::clamp(ux, c.gridBounds[0], c.gridBounds[2]) - c.gridBounds[0]) / (c.gridBounds[2] - c.gridBounds[0])
                            * (c.nx - 3);  // Control point i at ix = i; offset / span is in [0, 1], so no overflow
    const double iy = 1 + (std::clamp(uy, c.gridBounds[1], c.gridBounds[3]) - c.gridBounds[1]) / (c.gridBounds[3] - c.gridBounds[1]) * (c.ny - 3);
    const int x0 = std::min(static_cast<int>(ix), c.nx - 3);  // ix == nx - 2 on xMax uses the last span at t = 1
    const int y0 = std::min(static_cast<int>(iy), c.ny - 3);
    const auto bx = cubicBasis(ix - x0);
    const auto by = cubicBasis(iy - y0);
    std::array<double, 2> delta{{0, 0}};
    for(int y = 0; y < 4; ++y) {
        for(int x = 0; x < 4; ++x) {
            const auto i = 2 * static_cast<size_t>((y0 - 1 + y) * c.nx + x0 - 1 + x);
            delta[0] += by[y] * bx[x] * c.controlPoints[i];
            delta[1] += by[y] * bx[x] * c.controlPoints[i + 1];
        }
    }
    return delta;
}

}  // namespace

void validateDistortionRefinement(const DistortionRefinement& c) {
    const auto finite = [](double v) { return std::isfinite(v); };
    require(c.nx >= 4 && c.ny >= 4 && c.nx <= 128 && c.ny <= 128 && c.controlPoints.size() == 2 * static_cast<size_t>(c.nx) * c.ny,
            "Invalid distortion refinement grid size or control point count");
    require(std::all_of(c.gridBounds.begin(), c.gridBounds.end(), finite) && std::isfinite(c.gridBounds[2] - c.gridBounds[0])
                && std::isfinite(c.gridBounds[3] - c.gridBounds[1]) && c.gridBounds[0] < c.gridBounds[2] && c.gridBounds[1] < c.gridBounds[3],
            "Invalid distortion refinement grid bounds");
    require(std::all_of(c.controlPoints.begin(), c.controlPoints.end(), finite), "Nonfinite distortion refinement control points");
}

std::optional<DistortionRefinement> findDistortionRefinement(const EepromData& eeprom, CameraBoardSocket socket) {
    const auto it = eeprom.distortionRefinements.find(socket);
    if(it == eeprom.distortionRefinements.end()) return std::nullopt;
    try {
        validateDistortionRefinement(it->second);
    } catch(const std::invalid_argument& e) {
        throw std::runtime_error("Invalid distortion refinement of camera " + toString(socket) + ": " + e.what());
    }
    return it->second;
}

bool hasCalibratedDistortion(const EepromData& eeprom, CameraBoardSocket socket, std::vector<float> imageDistortion) {
    const auto it = eeprom.cameraData.find(socket);
    if(it == eeprom.cameraData.end()) return false;
    auto stored = it->second.distortionCoeff;
    const auto size = std::max(stored.size(), imageDistortion.size());  // Missing coefficients are zero
    stored.resize(size);
    imageDistortion.resize(size);
    return stored == imageDistortion;
}

std::array<double, 2> refinePixel(const DistortionRefinement& c,
                                  const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                  const std::array<double, 2>& pixel) {
    const auto apply = [](const auto& m, double x, double y) {  // Homogeneous: K may carry skew, rotation or perspective from ImgTransformation
        const double w = m[2][0] * x + m[2][1] * y + m[2][2];
        return std::array<double, 2>{{(m[0][0] * x + m[0][1] * y + m[0][2]) / w, (m[1][0] * x + m[1][1] * y + m[1][2]) / w}};
    };
    std::array<std::array<double, 3>, 3> k{};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) k[i][j] = static_cast<double>(intrinsicMatrix[i][j]);
    }
    const std::array<std::array<double, 3>, 3> adjugate = {
        {{{k[1][1] * k[2][2] - k[1][2] * k[2][1], k[0][2] * k[2][1] - k[0][1] * k[2][2], k[0][1] * k[1][2] - k[0][2] * k[1][1]}},
         {{k[1][2] * k[2][0] - k[1][0] * k[2][2], k[0][0] * k[2][2] - k[0][2] * k[2][0], k[0][2] * k[1][0] - k[0][0] * k[1][2]}},
         {{k[1][0] * k[2][1] - k[1][1] * k[2][0], k[0][1] * k[2][0] - k[0][0] * k[2][1], k[0][0] * k[1][1] - k[0][1] * k[1][0]}}}};
    const double det =
        k[0][0] * adjugate[0][0] + k[0][1] * adjugate[1][0] + k[0][2] * adjugate[2][0];  // adjugate = det * K^-1; the homogeneous division cancels det
    require(det != 0 && std::isfinite(det), "Singular or nonfinite intrinsic matrix");
    const auto u = apply(adjugate, pixel[0], pixel[1]);
    if(!std::isfinite(u[0]) || !std::isfinite(u[1])) return pixel;  // A nonfinite or huge pixel, or one on the vanishing line of K, stays as it is
    const auto d = refinementDelta(c, u[0], u[1]);
    return apply(k, u[0] + d[0], u[1] + d[1]);
}

std::vector<std::array<double, 2>> applyDistortionRefinement(const std::vector<std::array<double, 2>>& pixels,
                                                             const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                             const DistortionRefinement& refinement) {
    validateDistortionRefinement(refinement);
    std::vector<std::array<double, 2>> raw;
    raw.reserve(pixels.size());
    for(const auto& pixel : pixels) raw.push_back(refinePixel(refinement, intrinsicMatrix, pixel));
    return raw;
}

}  // namespace utility
}  // namespace dai
