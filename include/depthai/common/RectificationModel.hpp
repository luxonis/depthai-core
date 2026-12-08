#pragma once

#include <cstdint>

namespace dai {

/**
 * Lens model used to rectify stereo images.
 */
enum class RectificationModel : int32_t {
    /// OpenCV model of the calibration, even when a B-spline correction is stored
    OPENCV = 0,
    /// OpenCV model plus the B-spline correction of each camera (see CalibrationHandler::setBsplineCameraCalibration).
    /// Use OPENCV for frames a Camera output already corrected (ImgFrameCapability::enableBsplineCorrection).
    BSPLINE = 1
};

}  // namespace dai
