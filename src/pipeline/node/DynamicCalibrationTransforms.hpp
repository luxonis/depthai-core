#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <depthai/common/StereoPair.hpp>
#include <depthai/device/CalibrationHandler.hpp>
#include <depthai/device/Platform.hpp>
#include <depthai/pipeline/datatype/StereoDepthConfig.hpp>
#include <depthai/utility/matrixOps.hpp>
#include <limits>
#include <map>
#include <optional>
#include <stdexcept>
#include <vector>

namespace dai {
namespace node {
namespace detail {

using StereoDepthAlign = StereoDepthConfig::AlgorithmControl::DepthAlign;

inline StereoDepthAlign defaultStereoDepthAlignment(const StereoPair& pair, const CalibrationHandler& calibration, Platform platform) {
    if(platform == Platform::RVC4) {  // Same CAM_A proximity rule as the RVC4 firmware: keep both in sync
        try {
            const auto left = calibration.getCameraTranslationVector(pair.left, CameraBoardSocket::CAM_A, false);
            const auto right = calibration.getCameraTranslationVector(pair.right, CameraBoardSocket::CAM_A, false);
            const auto distance = [](const std::vector<float>& t) { return std::sqrt(t.at(0) * t.at(0) + t.at(1) * t.at(1) + t.at(2) * t.at(2)) / 100.f; };
            if(distance(right) < distance(left) * 0.8f) return StereoDepthAlign::RECTIFIED_RIGHT;
        } catch(const std::exception&) {  // Firmware also falls back to rectified-left without CAM_A extrinsics
        }
    }
    return StereoDepthAlign::RECTIFIED_LEFT;
}

inline CameraBoardSocket stereoDepthReferenceCamera(const StereoPair& pair,
                                                    const CalibrationHandler& calibration,
                                                    Platform platform,
                                                    StereoDepthAlign alignment = StereoDepthAlign::AUTO) {
    if(alignment == StereoDepthAlign::AUTO) alignment = defaultStereoDepthAlignment(pair, calibration, platform);
    switch(alignment) {
        case StereoDepthAlign::LEFT:
        case StereoDepthAlign::RECTIFIED_LEFT:
            return pair.left;
        case StereoDepthAlign::RIGHT:
        case StereoDepthAlign::RECTIFIED_RIGHT:
            return pair.right;
        case StereoDepthAlign::AUTO:
        case StereoDepthAlign::CENTER:
            throw std::invalid_argument("Stereo depth alignment has no single reference camera.");
    }
    throw std::invalid_argument("Invalid stereo depth alignment.");
}

struct ObservedIntrinsicsUpdate {  // Observed-stream camera matrices before and after DCL calibration
    std::vector<std::vector<float>> before;
    std::vector<std::vector<float>> after;
};

inline void transferPrincipalPointDelta(std::vector<std::vector<float>>& target,
                                        const std::vector<std::vector<float>>& before,
                                        const std::vector<std::vector<float>>& after) {
    const auto validPixelMatrix = [](const auto& matrix) {
        return matrix.size() == 3
               && std::all_of(
                   matrix.begin(),
                   matrix.end(),
                   [](const auto& row) { return row.size() == 3 && std::all_of(row.begin(), row.end(), [](float value) { return std::isfinite(value); }); })
               && matrix[2][0] == 0.f && matrix[2][1] == 0.f && matrix[2][2] == 1.f;
    };
    if(!validPixelMatrix(target) || !validPixelMatrix(before) || !validPixelMatrix(after) || before[0][0] != after[0][0] || before[0][1] != after[0][1]
       || before[1][0] != after[1][0] || before[1][1] != after[1][1]) {
        throw std::invalid_argument("Principal-point correction requires finite stream intrinsics with the same pixel scale and axes");
    }

    const double fx = before[0][0], fy = before[1][1], xy = before[0][1], yx = before[1][0];
    const double determinant = fx * fy - xy * yx;
    if(std::abs(determinant) < 1e-12) {
        throw std::invalid_argument("Principal-point correction requires an invertible stream intrinsics matrix");
    }

    const double dx = static_cast<double>(after[0][2]) - before[0][2];
    const double dy = static_cast<double>(after[1][2]) - before[1][2];
    const double normalizedX = (fy * dx - xy * dy) / determinant;
    const double normalizedY = (fx * dy - yx * dx) / determinant;
    const double cx = target[0][2] + target[0][0] * normalizedX + target[0][1] * normalizedY;
    const double cy = target[1][2] + target[1][0] * normalizedX + target[1][1] * normalizedY;
    if(!std::isfinite(cx) || !std::isfinite(cy) || std::abs(cx) > std::numeric_limits<float>::max() || std::abs(cy) > std::numeric_limits<float>::max()) {
        throw std::invalid_argument("Principal-point correction is outside the representable pixel range");
    }
    target[0][2] = static_cast<float>(cx);
    target[1][2] = static_cast<float>(cy);
}

inline bool hasFiniteStreamIntrinsics(const std::array<std::array<float, 3>, 3>& intrinsics) {
    return std::all_of(intrinsics.begin(), intrinsics.end(), [](const auto& row) {
        return std::all_of(row.begin(), row.end(), [](float value) { return std::isfinite(value); });
    });
}

inline bool isSupportedDclStreamIntrinsics(const std::array<std::array<float, 3>, 3>& intrinsics) {
    return hasFiniteStreamIntrinsics(intrinsics) && intrinsics[0][0] > 0.f && intrinsics[1][1] > 0.f && std::abs(intrinsics[0][1]) <= matrix::MATRIX_EQ_EPSILON
           && std::abs(intrinsics[1][0]) <= matrix::MATRIX_EQ_EPSILON && intrinsics[2] == std::array<float, 3>{0.f, 0.f, 1.f};
}

inline void requireStoredCalibrationResolutions(const CalibrationHandler& current, const CalibrationHandler& candidate) {
    const auto& originalCameras = current.getEepromData().cameraData;
    const auto& candidateCameras = candidate.getEepromData().cameraData;
    for(const auto& [socket, original] : originalCameras) {
        const auto camera = candidateCameras.find(socket);
        if(camera == candidateCameras.end() || camera->second.width != original.width || camera->second.height != original.height) {
            throw std::invalid_argument("A principal-point update must preserve the stored calibration resolution for " + toString(socket));
        }
    }
}

inline std::vector<std::vector<float>> updatedStreamIntrinsics(const std::vector<std::vector<float>>& observed,
                                                               CameraBoardSocket socket,
                                                               const CalibrationHandler& current,
                                                               const CalibrationHandler& candidate) {
    const auto [before, width, height] = current.getDefaultIntrinsics(socket);
    const auto [after, newWidth, newHeight] = candidate.getDefaultIntrinsics(socket);
    if(width != newWidth || height != newHeight) {
        throw std::invalid_argument("A principal-point update must preserve the stored calibration resolution for " + toString(socket));
    }
    auto updated = observed;
    transferPrincipalPointDelta(updated, before, after);
    return updated;
}

inline CalibrationHandler assembleDynamicCalibration(const CalibrationHandler& current,  // Unobserved cameras follow the anchor camera via factory extrinsics
                                                     const CalibrationHandler& factory,
                                                     const std::vector<CameraBoardSocket>& sockets,
                                                     const std::map<CameraBoardSocket, std::vector<std::vector<float>>>& calibratedPoses,
                                                     bool housingBase,
                                                     const std::vector<StereoPair>& stereoPairs,
                                                     Platform platform,
                                                     const std::map<CameraBoardSocket, ObservedIntrinsicsUpdate>& intrinsicsUpdates = {}) {
    if(calibratedPoses.empty()) throw std::invalid_argument("DynamicCalibration has no calibrated camera poses.");

    auto poses = calibratedPoses;
    std::optional<CameraBoardSocket> anchor;
    for(const auto& stereoPair : stereoPairs) {
        const auto candidate = stereoDepthReferenceCamera(stereoPair, current, platform);
        if(calibratedPoses.count(candidate)) {
            anchor = candidate;
            break;
        }
    }
    for(auto socket : sockets) {
        if(!calibratedPoses.count(socket)) {
            if(stereoPairs.empty()) {
                throw std::invalid_argument("DynamicCalibration requires a stereo pair to anchor unobserved cameras to factory extrinsics.");
            }
            if(!anchor) {
                throw std::invalid_argument(
                    "DynamicCalibration requires a stereo pair whose default depth reference camera is a calibration input to anchor unobserved cameras to "
                    "factory extrinsics.");
            }
            poses[socket] = matrix::matMul(factory.getCameraExtrinsics(*anchor, socket, false, LengthUnit::METER), calibratedPoses.at(*anchor));
        }
    }

    auto result = current;
    for(size_t idx = 0; idx + 1 < sockets.size(); ++idx) {
        auto cameraToBase = poses.at(sockets[idx]);
        matrix::invertSe3Matrix4x4InPlace(cameraToBase);
        const auto cameraToNext = matrix::matMul(poses.at(sockets[idx + 1]), cameraToBase);
        auto translation = matrix::extractTranslationVector(cameraToNext);
        for(auto& value : translation) value *= 100.0f;
        result.updateCameraExtrinsics(sockets[idx], sockets[idx + 1], matrix::extractRotationMatrix(cameraToNext), translation);
    }

    if(housingBase) {
        const auto& housingToOrigin = poses.at(current.getEepromData().housingExtrinsics.toCameraSocket);
        auto eeprom = result.getEepromData();
        eeprom.housingExtrinsics.rotationMatrix = matrix::extractRotationMatrix(housingToOrigin);  // EEPROM uses centimeters, DCL poses use meters
        eeprom.housingExtrinsics.translation = {100.0f * housingToOrigin[0][3], 100.0f * housingToOrigin[1][3], 100.0f * housingToOrigin[2][3]};
        result = CalibrationHandler(eeprom);
    }

    for(const auto& [socket, update] : intrinsicsUpdates) {
        if(update.before == update.after) continue;
        auto [storedIntrinsics, storedWidth, storedHeight] = current.getDefaultIntrinsics(socket);
        transferPrincipalPointDelta(storedIntrinsics, update.before, update.after);
        result.setCameraIntrinsics(socket, storedIntrinsics, storedWidth, storedHeight);
    }
    return result;
}

}  // namespace detail
}  // namespace node
}  // namespace dai
