#pragma once

#include <cmath>
#include <depthai/common/StereoPair.hpp>
#include <depthai/device/CalibrationHandler.hpp>
#include <depthai/device/Platform.hpp>
#include <depthai/pipeline/datatype/StereoDepthConfig.hpp>
#include <depthai/utility/matrixOps.hpp>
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

    if(!intrinsicsUpdates.empty()) {
        const auto& eepromCameras = result.getEepromData().cameraData;
        for(const auto& [socket, update] : intrinsicsUpdates) {
            const auto camIt = eepromCameras.find(socket);
            if(camIt == eepromCameras.end() || camIt->second.intrinsicMatrix.size() != 3 || update.before.size() != 3 || update.after.size() != 3) {
                continue;
            }
            const auto& oldObs = update.before;
            const auto& newObs = update.after;
            auto updatedEeprom = camIt->second.intrinsicMatrix;
            const float fxObs = oldObs[0][0];
            const float fyObs = oldObs[1][1];
            const float fxEeprom = updatedEeprom[0][0];
            const float fyEeprom = updatedEeprom[1][1];
            if(!std::isfinite(fxObs) || !std::isfinite(fyObs) || std::abs(fxObs) < 1e-6f || std::abs(fyObs) < 1e-6f || !std::isfinite(fxEeprom)
               || !std::isfinite(fyEeprom)) {
                continue;
            }
            // Scale observed-stream delta back to EEPROM resolution; exact even under arbitrary crop or resize.
            const float invScaleX = fxEeprom / fxObs;
            const float invScaleY = fyEeprom / fyObs;
            updatedEeprom[0][0] = fxEeprom * (newObs[0][0] / fxObs);
            updatedEeprom[1][1] = fyEeprom * (newObs[1][1] / fyObs);
            updatedEeprom[0][2] += (newObs[0][2] - oldObs[0][2]) * invScaleX;
            updatedEeprom[1][2] += (newObs[1][2] - oldObs[1][2]) * invScaleY;
            result.setCameraIntrinsics(socket, updatedEeprom, camIt->second.width, camIt->second.height);
        }
    }
    return result;
}

}  // namespace detail
}  // namespace node
}  // namespace dai
