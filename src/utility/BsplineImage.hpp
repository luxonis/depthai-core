#pragma once

#include <stdexcept>

#include "depthai/device/CalibrationHandler.hpp"
#include "utility/BsplineUtils.hpp"

namespace dai {
namespace utility {

inline BsplineCorrection requireBsplineCorrection(const CalibrationHandler& calibration, CameraBoardSocket socket) {
    const auto correction = calibration.getBsplineCorrection(socket);
    if(!correction) {
        throw std::runtime_error("B-spline correction is enabled, but camera " + toString(socket)
                                 + " has no B-spline correction. Set it with CalibrationHandler::setBsplineCorrection and "
                                   "Pipeline::setCalibrationData, or build the pipeline without Pipeline::enableBsplineCorrection");
    }
    validateBspline(*correction);
    return *correction;
}

}  // namespace utility
}  // namespace dai
