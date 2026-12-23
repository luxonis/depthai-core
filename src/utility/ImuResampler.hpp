#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "depthai/common/EepromData.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"

namespace dai {
namespace utility {

/**
 * Turns IMUData packets into one accel + gyro stream for visual-inertial odometry.
 *
 * A device packet repeats the last value of the slower sensor, and accel and gyro are not sampled at the same
 * instant. The resampler keeps each report once (strictly increasing timestamp per sensor), runs on the gyro clock
 * with accel linearly interpolated to each gyro stamp, and returns interval means: the sample stamped t holds the
 * trapezoid mean over (previous t, t]. An estimator that holds each sample over the interval ending at its stamp
 * (Basalt) then has no half-period lag.
 */
class ImuResampler {
   public:
    struct Sample {
        int64_t tNs;            ///< IMUReport::getTimestamp() of the gyro report plus the time offset, in ns
        Eigen::Vector3d accel;  ///< m/s^2, mean over (previous tNs, tNs]
        Eigen::Vector3d gyro;   ///< rad/s, mean over (previous tNs, tNs]
    };

    /**
     * Apply the factory IMU calibration to RAW reports (ACCELEROMETER_RAW, GYROSCOPE_RAW). The EEPROM affine
     * v' = M (R v) + b is defined in the camera-aligned frame (R = imuExtrinsics rotation); it is applied in the raw
     * IMU frame as v' = R^T M R v + R^T b. Missing or malformed entries leave that sensor uncorrected.
     */
    void setCalibration(const EepromData& eeprom);

    /// Added to every output stamp: t = t_report + offset. Positive when the IMU stamps are early.
    void setTimeOffset(int64_t offsetNs) {
        timeOffsetNs = offsetNs;
    }

    /// @returns the samples completed by this packet batch, in strictly increasing time
    std::vector<Sample> add(const IMUData& data);

    /// Reports waiting for the other sensor. Bounded: a sensor that stops cannot grow it without limit.
    size_t pending() const {
        return accel.size() + gyro.size();
    }

   private:
    struct Affine {
        Eigen::Matrix3d M = Eigen::Matrix3d::Identity();
        Eigen::Vector3d b = Eigen::Vector3d::Zero();
    };
    Affine accelCal, gyroCal;
    std::deque<std::pair<int64_t, Eigen::Vector3d>> accel, gyro;
    int64_t lastAccelNs = 0, lastGyroNs = 0, timeOffsetNs = 0;
    std::optional<std::pair<Eigen::Vector3d, Eigen::Vector3d>> prevPoint;  // accel, gyro at the previous gyro stamp
};

}  // namespace utility
}  // namespace dai
