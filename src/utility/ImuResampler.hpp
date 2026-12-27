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

class ImuResampler {
   public:
    struct Sample {             // Basalt holds a sample over the interval ending at its stamp, so a mean over it has no lag
        int64_t tNs;            // gyro report stamp plus the time offset
        Eigen::Vector3d accel;  // m/s^2, mean over (previous tNs, tNs]
        Eigen::Vector3d gyro;   // rad/s, mean over (previous tNs, tNs]
    };

    void setCalibration(const EepromData& eeprom);  // for RAW reports; missing or malformed entries leave a sensor uncorrected

    void setTimeOffset(int64_t offsetNs) {
        timeOffsetNs = offsetNs;
    }

    std::vector<Sample> add(const IMUData& data);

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
