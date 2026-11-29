#pragma once

#include <cstdint>

namespace dai {

/**
 * Lens model used to rectify stereo images.
 */
enum class RectificationModel : int32_t {
    /// OpenCV distortion model of the calibration, even when a B-spline lens model is stored
    OPENCV = 0,
    /// B-spline lens models of the calibration (see CalibrationHandler::setBsplineCameraCalibration)
    BSPLINE = 1
};

}  // namespace dai
