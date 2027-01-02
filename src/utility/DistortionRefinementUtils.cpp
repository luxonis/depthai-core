#include "utility/DistortionRefinementUtils.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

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

std::array<double, 2> applyHomography(const std::array<std::array<double, 3>, 3>& m, double x, double y) {
    const double w = m[2][0] * x + m[2][1] * y + m[2][2];
    if(w == 0) return {{std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity()}};
    return {{(m[0][0] * x + m[0][1] * y + m[0][2]) / w, (m[1][0] * x + m[1][1] * y + m[1][2]) / w}};
}

}  // namespace

void validateDistortionRefinement(const DistortionRefinement& c) {
    const auto finite = [](double v) { return std::isfinite(v); };
    require(c.nx >= 4 && c.ny >= 4 && c.nx <= 128 && c.ny <= 128 && c.coefficients.size() == 2 * static_cast<size_t>(c.nx) * c.ny,
            "Invalid distortion refinement grid size or coefficient count");
    require(std::all_of(c.gridBounds.begin(), c.gridBounds.end(), finite) && std::isfinite(c.gridBounds[2] - c.gridBounds[0])
                && std::isfinite(c.gridBounds[3] - c.gridBounds[1]) && c.gridBounds[0] < c.gridBounds[2] && c.gridBounds[1] < c.gridBounds[3],
            "Invalid distortion refinement grid bounds");
    require(std::all_of(c.coefficients.begin(), c.coefficients.end(), finite), "Nonfinite distortion refinement coefficients");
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
    if(imageDistortion.empty()) return false;  // Rectification and ImageManip mark their undistorted output this way
    const auto it = eeprom.cameraData.find(socket);
    if(it == eeprom.cameraData.end()) return false;
    auto stored = it->second.distortionCoeff;
    const auto size = std::max(stored.size(), imageDistortion.size());
    stored.resize(size);
    imageDistortion.resize(size);
    return stored == imageDistortion;
}

DistortionRefinementEvaluator::DistortionRefinementEvaluator(DistortionRefinement input, const std::array<std::array<float, 3>, 3>& intrinsicMatrix)
    : refinement(std::move(input)) {
    validateDistortionRefinement(refinement);
    spanX = refinement.gridBounds[2] - refinement.gridBounds[0];
    spanY = refinement.gridBounds[3] - refinement.gridBounds[1];
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) k[i][j] = static_cast<double>(intrinsicMatrix[i][j]);
    }
    adjugate = {{{{k[1][1] * k[2][2] - k[1][2] * k[2][1], k[0][2] * k[2][1] - k[0][1] * k[2][2], k[0][1] * k[1][2] - k[0][2] * k[1][1]}},
                 {{k[1][2] * k[2][0] - k[1][0] * k[2][2], k[0][0] * k[2][2] - k[0][2] * k[2][0], k[0][2] * k[1][0] - k[0][0] * k[1][2]}},
                 {{k[1][0] * k[2][1] - k[1][1] * k[2][0], k[0][1] * k[2][0] - k[0][0] * k[2][1], k[0][0] * k[1][1] - k[0][1] * k[1][0]}}}};
    const double det =
        k[0][0] * adjugate[0][0] + k[0][1] * adjugate[1][0] + k[0][2] * adjugate[2][0];  // adjugate = det * K^-1; the homogeneous division cancels det
    require(det != 0 && std::isfinite(det), "Singular or nonfinite intrinsic matrix");
}

std::array<double, 2> DistortionRefinementEvaluator::refine(const std::array<double, 2>& pixel) const {
    const auto u = applyHomography(adjugate, pixel[0], pixel[1]);
    if(!std::isfinite(u[0]) || !std::isfinite(u[1])) return pixel;  // A nonfinite or huge pixel, or one on the vanishing line of K, stays as it is
    const auto& c = refinement;
    const double ix = 1
                      + (std::clamp(u[0], c.gridBounds[0], c.gridBounds[2]) - c.gridBounds[0]) / spanX
                            * (c.nx - 3);  // Grid node i at ix = i; offset / span is in [0, 1], so no overflow
    const double iy = 1 + (std::clamp(u[1], c.gridBounds[1], c.gridBounds[3]) - c.gridBounds[1]) / spanY * (c.ny - 3);
    const int x0 = std::min(static_cast<int>(ix), c.nx - 3);  // ix == nx - 2 on xMax uses the last span at t = 1
    const int y0 = std::min(static_cast<int>(iy), c.ny - 3);
    const auto bx = cubicBasis(ix - x0);
    const auto by = cubicBasis(iy - y0);
    std::array<double, 2> delta{{0, 0}};
    for(int y = 0; y < 4; ++y) {
        for(int x = 0; x < 4; ++x) {
            const auto i = 2 * static_cast<size_t>((y0 - 1 + y) * c.nx + x0 - 1 + x);
            delta[0] += by[y] * bx[x] * c.coefficients[i];
            delta[1] += by[y] * bx[x] * c.coefficients[i + 1];
        }
    }
    return applyHomography(k, u[0] + delta[0], u[1] + delta[1]);
}

std::vector<std::array<double, 2>> refinePixels(const DistortionRefinement& refinement,
                                                const std::array<std::array<float, 3>, 3>& intrinsicMatrix,
                                                const std::vector<std::array<double, 2>>& pixels) {
    const DistortionRefinementEvaluator evaluator(refinement, intrinsicMatrix);
    std::vector<std::array<double, 2>> raw;
    raw.reserve(pixels.size());
    for(const auto& pixel : pixels) raw.push_back(evaluator.refine(pixel));
    return raw;
}

ImageRefinementLookup::ImageRefinementLookup(std::function<std::optional<EepromData>()> readCalibration, std::function<uint32_t()> readEepromId)
    : readCalibration(std::move(readCalibration)), readEepromId(std::move(readEepromId)) {}

std::shared_ptr<const DistortionRefinement> ImageRefinementLookup::find(CameraBoardSocket socket, const std::vector<float>& imageDistortion) {
    const auto eepromId = readEepromId();
    if(lastEepromId == eepromId && lastSocket == socket && lastDistortion == imageDistortion) return refinement;
    refinement = nullptr;
    const auto eeprom = readCalibration();
    if(eeprom && hasCalibratedDistortion(*eeprom, socket, imageDistortion)) {
        if(auto found = findDistortionRefinement(*eeprom, socket)) refinement = std::make_shared<const DistortionRefinement>(std::move(*found));
    }
    lastEepromId = eepromId;
    lastSocket = socket;
    lastDistortion = imageDistortion;
    return refinement;
}

}  // namespace utility
}  // namespace dai
