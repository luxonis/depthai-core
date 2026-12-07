#include "ImgTransformationUtils.hpp"

#include <stdexcept>

#include "depthai/utility/matrixOps.hpp"

namespace dai {
namespace gate {

ImgTransformation getCalibratedTransformation(const CalibrationHandler& calib,
                                              CameraBoardSocket socket,
                                              size_t sourceWidth,
                                              size_t sourceHeight,
                                              const std::shared_ptr<spdlog::logger>& logger) {
    const auto intrinsics = matrix::vectorMatrixToMatrix3x3(calib.getCameraIntrinsics(socket, static_cast<int>(sourceWidth), static_cast<int>(sourceHeight)));
    CameraBoardSocket originSocket = CameraBoardSocket::AUTO;  // getExtrinsicsToOrigin always writes a real socket here or throws
    Extrinsics extrinsics(calib.getExtrinsicsToOrigin(socket, false, originSocket), originSocket, LengthUnit::CENTIMETER);
    try {
        const auto specTranslation = calib.getCameraTranslationVector(socket, originSocket, true, LengthUnit::CENTIMETER);
        extrinsics.specTranslation = {specTranslation[0], specTranslation[1], specTranslation[2]};
    } catch(const std::exception& e) {
        logger->debug("No spec translation available for camera on socket {} to origin socket {}: {}",
                      static_cast<int>(socket),
                      static_cast<int>(originSocket),
                      e.what());
    }
    return ImgTransformation(sourceWidth, sourceHeight, intrinsics, calib.getDistortionModel(socket), calib.getDistortionCoefficients(socket), extrinsics);
}

ImgTransformation prepareMultiDeviceTransformation(ImgTransformation transformation,
                                                   const std::string& deviceId,
                                                   const beta::MultiDeviceCalibrationHandler* multiDeviceCalibration,
                                                   bool& warnedForMismatch,
                                                   const std::shared_ptr<spdlog::logger>& logger) {
    if(deviceId.empty() || deviceId == "xlink-server") {
        return transformation;
    }

    auto extrinsics = transformation.getExtrinsics();
    extrinsics.toDeviceId = deviceId;
    transformation.setExtrinsics(extrinsics);

    if(multiDeviceCalibration == nullptr || extrinsics.toCameraSocket == CameraBoardSocket::AUTO || extrinsics.rotationMatrix.empty()) {
        return transformation;
    }

    try {
        const auto bridge = multiDeviceCalibration->getExtrinsicsToOrigin(deviceId, extrinsics.toCameraSocket);
        if(bridge.has_value()) {
            transformation.rebaseExtrinsics(*bridge);
        }
    } catch(const std::exception& ex) {
        if(!warnedForMismatch && logger) {  // Should not happen (the RPC handlers reject mismatches): keep local metadata, do not drop frames
            warnedForMismatch = true;
            logger->warn("Multi-device calibration not applied for socket {}: {}", toString(extrinsics.toCameraSocket), ex.what());
        }
    }
    return transformation;
}

}  // namespace gate
}  // namespace dai
