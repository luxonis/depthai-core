#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>

#include "utility/ImuResampler.hpp"

namespace {

constexpr int64_t MS = 1000000;

void stamp(dai::IMUReport& r, int64_t tNs) {
    r.timestamp.sec = tNs / 1000000000;
    r.timestamp.nsec = tNs % 1000000000;
}

// Accel sample n at 2.5 ms + 10 ms * n (100 Hz) with value n * (1, -2, 0.5); gyro sample m at 5 ms * m (200 Hz) with
// value m * (0.25, 1, -1). Both are linear ramps in time, exact in float.
int64_t accelT(int n) {
    return 2 * MS + MS / 2 + 10 * MS * n;
}
int64_t gyroT(int m) {
    return 5 * MS * m;
}
double accelRamp(double tNs, int axis) {
    const double n = (tNs - accelT(0)) / (10.0 * MS);
    return n * std::array<double, 3>{1, -2, 0.5}[axis];
}
double gyroRamp(double tNs, int axis) {
    return tNs / (5.0 * MS) * std::array<double, 3>{0.25, 1, -1}[axis];
}

// One packet per gyro sample, carrying the latest accel sample (held, as the device repeats the slower sensor).
// lastAccel caps the accel stream, to simulate an accelerometer that stops.
std::vector<dai::IMUPacket> devicePackets(int gyroCount, int lastAccel) {
    std::vector<dai::IMUPacket> pkts;
    for(int m = 1; m <= gyroCount; m++) {
        int n = 0;
        while(n + 1 <= lastAccel && accelT(n + 1) <= gyroT(m)) n++;
        dai::IMUPacket p;
        stamp(p.acceleroMeter, accelT(n));
        p.acceleroMeter.x = float(n);
        p.acceleroMeter.y = float(-2 * n);
        p.acceleroMeter.z = float(0.5 * n);
        stamp(p.gyroscope, gyroT(m));
        p.gyroscope.x = float(0.25 * m);
        p.gyroscope.y = float(m);
        p.gyroscope.z = float(-m);
        pkts.push_back(p);
    }
    return pkts;
}

std::vector<dai::utility::ImuResampler::Sample> feed(dai::utility::ImuResampler& r, const std::vector<dai::IMUPacket>& pkts, size_t batch) {
    std::vector<dai::utility::ImuResampler::Sample> out;
    for(size_t i = 0; i < pkts.size(); i += batch) {
        dai::IMUData d;
        d.packets.assign(pkts.begin() + i, pkts.begin() + std::min(pkts.size(), i + batch));
        auto s = r.add(d);
        out.insert(out.end(), s.begin(), s.end());
    }
    return out;
}

}  // namespace

TEST_CASE("ImuResampler outputs interval means of linear ramps on the gyro clock") {
    dai::utility::ImuResampler r;
    const auto out = feed(r, devicePackets(400, 1000), 7);  // 2 s, batches that split packets unevenly

    REQUIRE(out.size() > 390);
    for(size_t i = 0; i < out.size(); i++) {
        const auto& s = out[i];
        if(i > 0) REQUIRE(s.tNs - out[i - 1].tNs == 5 * MS);  // strictly increasing, nothing lost or repeated
        const double mid = s.tNs - 2.5 * MS;                  // mean of a ramp over (t - 5 ms, t] = value at the midpoint
        for(int k = 0; k < 3; k++) {
            REQUIRE(s.accel[k] == Catch::Approx(accelRamp(mid, k)).margin(1e-9));
            REQUIRE(s.gyro[k] == Catch::Approx(gyroRamp(mid, k)).margin(1e-9));
        }
    }
}

TEST_CASE("ImuResampler adds the time offset to the stamps: t = t_report + offset") {
    dai::utility::ImuResampler plain, shifted;
    shifted.setTimeOffset(-5 * MS);  // IMU stamps 5 ms late against the frames
    const auto a = feed(plain, devicePackets(100, 1000), 7);
    const auto b = feed(shifted, devicePackets(100, 1000), 7);
    REQUIRE(a.size() == b.size());
    for(size_t i = 0; i < a.size(); i++) {
        REQUIRE(b[i].tNs == a[i].tNs - 5 * MS);
        REQUIRE(b[i].gyro == a[i].gyro);  // values are unchanged; only the time moves
    }
}

TEST_CASE("ImuResampler stays bounded when the accelerometer stops") {
    dai::utility::ImuResampler r;
    const auto out = feed(r, devicePackets(20000, 100), 20);  // accel stops after 1 s, gyro runs 100 s

    REQUIRE(!out.empty());
    REQUIRE(out.back().tNs <= accelT(100));
    REQUIRE(r.pending() <= 1002);
}

TEST_CASE("ImuResampler applies the EEPROM affine in the raw IMU frame") {
    dai::EepromData e;
    const std::vector<std::vector<float>> R = {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}};
    e.imuExtrinsics.rotationMatrix = R;
    e.imuCalibrationParams.accelerometer = {{1.1f, 0.01f, 0, 0.2f}, {0, 0.9f, 0.02f, -0.1f}, {0.03f, 0, 1.05f, 0.3f}};
    e.imuCalibrationParams.gyroscope = {{0.98f, 0, 0.01f, 0.002f}, {0.02f, 1.01f, 0, -0.001f}, {0, 0.01f, 1.02f, 0.003f}};
    dai::utility::ImuResampler r;
    r.setCalibration(e);

    // Constant raw reading v: the device convention rotates to the camera-aligned frame, applies M v + b, and the
    // node works in the raw frame, so the expected value is R^T (M R v + b).
    const std::array<double, 3> v = {1, 2, 3};
    auto expected = [&](const std::vector<std::vector<float>>& M) {
        std::array<double, 3> Rv{}, c{}, out{};
        for(int i = 0; i < 3; i++)
            for(int j = 0; j < 3; j++) Rv[i] += R[i][j] * v[j];
        for(int i = 0; i < 3; i++) {
            c[i] = M[i][3];
            for(int j = 0; j < 3; j++) c[i] += M[i][j] * Rv[j];
        }
        for(int i = 0; i < 3; i++)
            for(int j = 0; j < 3; j++) out[i] += R[j][i] * c[j];
        return out;
    };
    auto pkts = devicePackets(50, 1000);
    for(auto& p : pkts) {
        p.acceleroMeter.x = p.gyroscope.x = 1;
        p.acceleroMeter.y = p.gyroscope.y = 2;
        p.acceleroMeter.z = p.gyroscope.z = 3;
    }
    const auto out = feed(r, pkts, 5);
    const auto ea = expected(e.imuCalibrationParams.accelerometer), eg = expected(e.imuCalibrationParams.gyroscope);
    REQUIRE(!out.empty());
    for(const auto& s : out)
        for(int k = 0; k < 3; k++) {
            REQUIRE(s.accel[k] == Catch::Approx(ea[k]).margin(1e-9));
            REQUIRE(s.gyro[k] == Catch::Approx(eg[k]).margin(1e-9));
        }
}

TEST_CASE("ImuResampler handles a gap, a repeated packet and an old packet in the stream") {
    auto pkts = devicePackets(300, 1000);
    pkts.erase(pkts.begin() + 100, pkts.begin() + 103);  // gyro samples 101-103 lost: a 20 ms gap
    pkts.insert(pkts.begin() + 200, pkts[199]);          // one packet delivered twice
    pkts.insert(pkts.begin() + 250, pkts[150]);          // one old packet delivered late
    dai::utility::ImuResampler r;
    const auto out = feed(r, pkts, 7);

    REQUIRE(out.size() > 280);
    bool sawGap = false;
    for(size_t i = 1; i < out.size(); i++) {
        const int64_t dt = out[i].tNs - out[i - 1].tNs;
        REQUIRE((dt == 5 * MS || dt == 20 * MS));  // no zero, negative or repeated interval
        sawGap |= dt == 20 * MS;
        const double mid = out[i].tNs - dt / 2.0;  // still the exact mean of the ramp over the (longer) interval
        for(int k = 0; k < 3; k++) {
            REQUIRE(out[i].accel[k] == Catch::Approx(accelRamp(mid, k)).margin(1e-9));
            REQUIRE(out[i].gyro[k] == Catch::Approx(gyroRamp(mid, k)).margin(1e-9));
        }
    }
    REQUIRE(sawGap);
}
