#include "utility/ImuResampler.hpp"

namespace dai {
namespace utility {

namespace {
constexpr size_t MAX_QUEUED = 1000;  // 5 s at 200 Hz

int64_t toNs(const IMUReport& r) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(r.getTimestamp().time_since_epoch()).count();
}

// EEPROM [M | b] (camera-aligned frame) -> R^T M R, R^T b (raw IMU frame).
void toRawFrame(const std::vector<std::vector<float>>& m, const Eigen::Matrix3d& R, Eigen::Matrix3d& M, Eigen::Vector3d& b) {
    if(m.size() != 3 || m[0].size() < 4 || m[1].size() < 4 || m[2].size() < 4) return;
    for(int r = 0; r < 3; r++) {
        for(int c = 0; c < 3; c++) M(r, c) = m[r][c];
        b(r) = m[r][3];
    }
    M = R.transpose() * M * R;
    b = R.transpose() * b;
}
}  // namespace

void ImuResampler::setCalibration(const EepromData& eeprom) {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    const auto& rm = eeprom.imuExtrinsics.rotationMatrix;
    if(rm.size() == 3 && rm[0].size() == 3 && rm[1].size() == 3 && rm[2].size() == 3)
        for(int r = 0; r < 3; r++)
            for(int c = 0; c < 3; c++) R(r, c) = rm[r][c];
    toRawFrame(eeprom.imuCalibrationParams.accelerometer, R, accelCal.M, accelCal.b);
    toRawFrame(eeprom.imuCalibrationParams.gyroscope, R, gyroCal.M, gyroCal.b);
}

std::vector<ImuResampler::Sample> ImuResampler::add(const IMUData& data) {
    for(const auto& p : data.packets) {
        const auto& a = p.acceleroMeter;
        const auto& g = p.gyroscope;
        const int64_t ta = toNs(a), tg = toNs(g);
        if(ta > lastAccelNs) {
            lastAccelNs = ta;
            accel.emplace_back(ta, accelCal.M * Eigen::Vector3d(a.x, a.y, a.z) + accelCal.b);
        }
        if(tg > lastGyroNs) {
            lastGyroNs = tg;
            gyro.emplace_back(tg, gyroCal.M * Eigen::Vector3d(g.x, g.y, g.z) + gyroCal.b);
        }
    }
    while(accel.size() > MAX_QUEUED) accel.pop_front();
    while(gyro.size() > MAX_QUEUED) gyro.pop_front();

    // Emit every gyro sample bracketed by two accel samples, with accel interpolated to its time.
    std::vector<Sample> out;
    while(!gyro.empty() && accel.size() >= 2) {
        const auto [t, w] = gyro.front();
        if(t > accel.back().first) break;
        gyro.pop_front();
        if(t < accel.front().first) continue;
        while(accel.size() > 2 && accel[1].first <= t) accel.pop_front();
        const auto& [t0, a0] = accel[0];
        const auto& [t1, a1] = accel[1];
        const double alpha = t1 > t0 ? double(t - t0) / double(t1 - t0) : 0.0;
        const Eigen::Vector3d acc = a0 + alpha * (a1 - a0);
        if(prevPoint) out.push_back({t + timeOffsetNs, 0.5 * (acc + prevPoint->first), 0.5 * (w + prevPoint->second)});
        prevPoint.emplace(acc, w);
    }
    return out;
}

}  // namespace utility
}  // namespace dai
