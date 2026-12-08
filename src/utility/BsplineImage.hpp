#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"

namespace dai {
namespace utility {

/// B-spline correction of a camera for one of its images, or nullopt if the image is already undistorted
inline std::optional<BsplineCameraCalibration> rawImageBspline(const CalibrationHandler& calibration,
                                                               CameraBoardSocket socket,
                                                               const std::vector<float>& imageDistortion) {
    const auto cameraDistortion = calibration.getDistortionCoefficients(socket);
    const auto coefficient = [](const std::vector<float>& values, size_t i) { return i < values.size() ? values[i] : 0.0f; };
    for(size_t i = 0; i < std::max(cameraDistortion.size(), imageDistortion.size()); ++i) {
        if(std::abs(coefficient(cameraDistortion, i) - coefficient(imageDistortion, i)) > 1e-6f) return std::nullopt;  // undistorted image
    }
    return calibration.getBsplineCameraCalibration(socket);
}

}  // namespace utility
}  // namespace dai
