#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <depthai/common/StereoPair.hpp>
#include <depthai/device/CalibrationHandler.hpp>
#include <depthai/device/Platform.hpp>
#include <depthai/pipeline/datatype/StereoDepthConfig.hpp>
#include <depthai/utility/matrixOps.hpp>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

namespace dai {
namespace node {
namespace detail {

using StereoDepthAlign = StereoDepthConfig::AlgorithmControl::DepthAlign;

inline bool isModularCameraBoard(const std::string& productName,
                                 const std::string& boardName) {  // User-mounted cameras: DCL must not force a perpendicular baseline
    const auto containsFfc = [](std::string name) {
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        return name.find("FFC") != std::string::npos;
    };
    return containsFfc(productName) || containsFfc(boardName);
}

inline std::vector<CameraBoardSocket> buildSocketConnection(const EepromData& eepromData) {
    std::vector<CameraBoardSocket> referencedSockets;
    referencedSockets.reserve(eepromData.cameraData.size());
    for(const auto& [socket, info] : eepromData.cameraData) {
        (void)socket;
        if(info.extrinsics.toCameraSocket != CameraBoardSocket::AUTO) {
            referencedSockets.push_back(info.extrinsics.toCameraSocket);
        }
    }

    std::vector<CameraBoardSocket> headCandidates;
    headCandidates.reserve(eepromData.cameraData.size());
    for(const auto& [socket, info] : eepromData.cameraData) {
        (void)info;
        if(std::find(referencedSockets.begin(), referencedSockets.end(), socket) == referencedSockets.end()) {
            headCandidates.push_back(socket);
        }
    }

    if(headCandidates.size() != 1) {
        throw std::runtime_error("Calibration must contain a single socketConnection head.");
    }

    std::vector<CameraBoardSocket> connection;
    connection.reserve(eepromData.cameraData.size());

    auto currentSocket = headCandidates.front();
    while(currentSocket != CameraBoardSocket::AUTO) {
        if(std::find(connection.begin(), connection.end(), currentSocket) != connection.end()) {
            throw std::runtime_error("Cyclic socketConnection detected in calibration.");
        }

        const auto currentIt = eepromData.cameraData.find(currentSocket);
        if(currentIt == eepromData.cameraData.end()) {
            throw std::runtime_error("socketConnection references a socket missing from calibration.");
        }

        connection.push_back(currentSocket);
        currentSocket = currentIt->second.extrinsics.toCameraSocket;
    }

    if(connection.size() != eepromData.cameraData.size()) {
        throw std::runtime_error("Calibration socketConnection does not cover all calibrated sockets.");
    }

    return connection;
}

inline std::vector<std::vector<float>> computeBaseToSocketTransform(const CalibrationHandler& currentCalibration,
                                                                    const std::variant<CameraBoardSocket, HousingCoordinateSystem>& boardSocketBase,
                                                                    CameraBoardSocket boardSocket) {
    if(const auto* cameraBase = std::get_if<CameraBoardSocket>(&boardSocketBase)) {
        if(*cameraBase == boardSocket) {
            return {{1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}};
        }
        return currentCalibration.getCameraExtrinsics(*cameraBase, boardSocket, false, LengthUnit::METER);
    }

    auto socketToHousingTransform = currentCalibration.getHousingCalibration(boardSocket, HousingCoordinateSystem::AUTO, false, LengthUnit::METER);
    matrix::invertSe3Matrix4x4InPlace(socketToHousingTransform);
    return socketToHousingTransform;
}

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

inline CalibrationHandler assembleDynamicCalibration(const CalibrationHandler& current,  // Unobserved cameras follow the anchor camera via factory extrinsics
                                                     const CalibrationHandler& factory,
                                                     const std::vector<CameraBoardSocket>& sockets,
                                                     const std::map<CameraBoardSocket, std::vector<std::vector<float>>>& calibratedPoses,
                                                     bool housingBase,
                                                     const std::vector<StereoPair>& stereoPairs,
                                                     Platform platform) {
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
    return result;
}

}  // namespace detail
}  // namespace node
}  // namespace dai
