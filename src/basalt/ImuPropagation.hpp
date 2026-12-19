#pragma once

#include <deque>

#include "basalt/calibration/calibration.hpp"
#include "basalt/imu/preintegration.h"
#include "basalt/utils/imu_types.h"

namespace dai {
namespace basalt_vio {

/// Propagate an estimated state to IMU sample `s` (newer than the state) with Basalt's own integration step, the one
/// its IMU preintegration takes, plus gravity. Applies Basalt's IMU calibration and the state's biases to the sample.
inline void propagate(basalt::PoseVelBiasState<double>& x, const basalt::ImuData<double>& s, const basalt::Calibration<double>& calib) {
    basalt::ImuData<double> u = s;
    u.accel = calib.calib_accel_bias.getCalibrated(s.accel) - x.bias_accel;
    u.gyro = calib.calib_gyro_bias.getCalibrated(s.gyro) - x.bias_gyro;
    const double dt = double(s.t_ns - x.t_ns) * 1e-9;
    basalt::PoseVelState<double> next;
    basalt::IntegratedImuMeasurement<double>::propagateState(x, u, next);
    x.t_ns = next.t_ns;
    x.T_w_i = next.T_w_i;
    x.vel_w_i = next.vel_w_i + basalt::constants::g * dt;
    x.T_w_i.translation() += 0.5 * basalt::constants::g * dt * dt;
}

/// The IMU-rate pose: the latest frame state propagated by every newer IMU sample. Not thread-safe.
class ImuOdometry {
   public:
    static constexpr int64_t MAX_AGE_NS = 1000000000;  ///< older frame state: stale, the pose is held
    static constexpr size_t MAX_SAMPLES = 2000;        ///< buffer bound if the estimator stops producing states

    explicit ImuOdometry(const basalt::Calibration<double>& calib) : calib(calib) {}

    /// Start from a new frame state and replay the buffered samples newer than it. A held state is not propagated.
    void restart(const basalt::PoseVelBiasState<double>& frameState, bool hold) {
        while(!samples.empty() && samples.front().t_ns <= frameState.t_ns) samples.pop_front();
        state = frameState;
        frameTNs = frameState.t_ns;
        held = hold;
        if(!held)
            for(const auto& s : samples) propagate(state, s, calib);
    }

    /// Add a raw sample. @returns false before the first frame state.
    bool add(const basalt::ImuData<double>& raw) {
        samples.push_back(raw);
        if(samples.size() > MAX_SAMPLES) samples.pop_front();
        if(frameTNs < 0) return false;
        if(!held && !stale() && raw.t_ns > state.t_ns) propagate(state, raw, calib);
        return true;
    }

    /// The frame state is over 1 s older than the newest sample: no frames arrive, the pose is held.
    bool stale() const {
        return !samples.empty() && samples.back().t_ns - frameTNs > MAX_AGE_NS;
    }
    const basalt::PoseVelBiasState<double>& pose() const {
        return state;
    }
    /// Newest calibrated gyro minus the state's bias, IMU frame; zero without samples.
    Eigen::Vector3d angularVelocity() const {
        return samples.empty() ? Eigen::Vector3d::Zero() : Eigen::Vector3d(calib.calib_gyro_bias.getCalibrated(samples.back().gyro) - state.bias_gyro);
    }

   private:
    const basalt::Calibration<double>& calib;
    basalt::PoseVelBiasState<double> state;
    int64_t frameTNs = -1;
    bool held = false;
    std::deque<basalt::ImuData<double>> samples;  // raw samples newer than the frame state
};

}  // namespace basalt_vio
}  // namespace dai
