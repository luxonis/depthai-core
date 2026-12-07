#pragma once

#include <memory>
#include <string>

#include <spdlog/logger.h>

#include "depthai/beta/device/MultiDeviceCalibrationHandler.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/device/CalibrationHandler.hpp"

namespace dai {
namespace gate {

// The camera's transformation at sourceWidth x sourceHeight from the calibration: intrinsics, distortion and extrinsics to
// the calibration's origin camera, with the spec translation where the calibration has it. Throws if the calibration has no
// data for the socket.
ImgTransformation getCalibratedTransformation(const CalibrationHandler& calib,
                                              CameraBoardSocket socket,
                                              size_t sourceWidth,
                                              size_t sourceHeight,
                                              const std::shared_ptr<spdlog::logger>& logger);

ImgTransformation prepareMultiDeviceTransformation(ImgTransformation transformation,  // multiDeviceCalibration: nullptr when no graph is set
                                                   const std::string& deviceId,
                                                   const beta::MultiDeviceCalibrationHandler* multiDeviceCalibration,
                                                   bool& warnedForMismatch,
                                                   const std::shared_ptr<spdlog::logger>& logger);

}  // namespace gate
}  // namespace dai
