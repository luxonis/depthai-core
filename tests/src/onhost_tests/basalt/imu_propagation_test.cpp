#include <catch2/catch_all.hpp>
#include <cmath>

#include "basalt/ImuPropagation.hpp"

namespace {

constexpr int64_t MS = 1000000;

// 1 s at 200 Hz: gyro = rate about z, accel = what a resting IMU reads (minus gravity).
void run(double yawRate, basalt::PoseVelBiasState<double>& x) {
    basalt::Calibration<double> calib;
    for(int k = 1; k <= 200; k++) {
        basalt::ImuData<double> s;
        s.t_ns = 5 * MS * k;
        s.gyro = Eigen::Vector3d(0, 0, yawRate);
        s.accel = -basalt::constants::g;
        dai::basalt_vio::propagate(x, s, calib);
    }
}

}  // namespace

TEST_CASE("Stationary IMU keeps the pose") {
    basalt::PoseVelBiasState<double> x;
    x.T_w_i.translation() = Eigen::Vector3d(1, 2, 3);
    run(0, x);
    REQUIRE(x.t_ns == 1000 * MS);
    REQUIRE((x.T_w_i.translation() - Eigen::Vector3d(1, 2, 3)).norm() < 1e-12);
    REQUIRE(x.T_w_i.so3().log().norm() < 1e-12);
    REQUIRE(x.vel_w_i.norm() < 1e-12);
}

TEST_CASE("Constant rotation rate integrates to the expected yaw, in place") {
    basalt::PoseVelBiasState<double> x;
    run(0.5, x);
    const Eigen::Vector3d rot = x.T_w_i.so3().log();
    REQUIRE(rot.z() == Catch::Approx(0.5).margin(1e-12));
    REQUIRE(rot.head<2>().norm() < 1e-12);
    REQUIRE(x.T_w_i.translation().norm() < 1e-12);  // accel rotates with the body, so it still cancels gravity
}

TEST_CASE("Gyro bias is removed before integration") {
    basalt::PoseVelBiasState<double> x;
    x.bias_gyro = Eigen::Vector3d(0, 0, 0.5);
    run(0.5, x);
    REQUIRE(x.T_w_i.so3().log().norm() < 1e-12);
}

TEST_CASE("Matches Basalt's preintegrated prediction on a general motion, with IMU calibration applied once") {
    basalt::Calibration<double> calib;
    calib.calib_accel_bias.getParam() << 0.05, -0.03, 0.02, 0.01, 0.002, -0.003, 0.004, 0.001, -0.002;
    calib.calib_gyro_bias.getParam() << 0.002, -0.001, 0.003, 0.01, 0.001, -0.002, 0.003, -0.01, 0.002, 0.001, -0.003, 0.005;
    basalt::PoseVelBiasState<double> x;
    x.bias_gyro = Eigen::Vector3d(0.01, -0.02, 0.03);
    x.bias_accel = Eigen::Vector3d(0.1, 0.05, -0.2);
    basalt::IntegratedImuMeasurement<double> imm(0, x.bias_gyro, x.bias_accel);
    for(int k = 1; k <= 50; k++) {
        basalt::ImuData<double> s;
        s.t_ns = 5 * MS * k;
        s.gyro = Eigen::Vector3d(0.3, -0.2, 0.5) * std::sin(0.1 * k);
        s.accel = Eigen::Vector3d(1, 0.5, 9.81 + std::cos(0.2 * k));
        dai::basalt_vio::propagate(x, s, calib);
        s.accel = calib.calib_accel_bias.getCalibrated(s.accel);  // what Basalt's estimator integrates
        s.gyro = calib.calib_gyro_bias.getCalibrated(s.gyro);
        imm.integrate(s, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
    }
    basalt::PoseVelState<double> predicted;
    imm.predictState(basalt::PoseVelState<double>(), basalt::constants::g, predicted);
    REQUIRE((x.T_w_i.translation() - predicted.T_w_i.translation()).norm() < 1e-12);
    REQUIRE((x.vel_w_i - predicted.vel_w_i).norm() < 1e-12);
    REQUIRE((x.T_w_i.so3().inverse() * predicted.T_w_i.so3()).log().norm() < 1e-12);
}

namespace {
basalt::ImuData<double> restingSample(int64_t tNs) {
    basalt::ImuData<double> s;
    s.t_ns = tNs;
    s.gyro = Eigen::Vector3d(0, 0, 0.5);
    s.accel = -basalt::constants::g;
    return s;
}
}  // namespace

TEST_CASE("ImuOdometry replays the samples newer than a frame state") {
    basalt::Calibration<double> calib;
    dai::basalt_vio::ImuOdometry odom(calib);
    REQUIRE_FALSE(odom.add(restingSample(5 * MS)));  // no frame state yet
    for(int k = 2; k <= 40; k++) odom.add(restingSample(5 * MS * k));
    basalt::PoseVelBiasState<double> frame;
    frame.t_ns = 100 * MS;
    odom.restart(frame, false);
    REQUIRE(odom.pose().t_ns == 200 * MS);
    REQUIRE(odom.pose().T_w_i.so3().log().z() == Catch::Approx(0.5 * 0.1).margin(1e-12));  // 20 samples x 5 ms x 0.5 rad/s
    REQUIRE(odom.angularVelocity().z() == Catch::Approx(0.5));
}

TEST_CASE("ImuOdometry holds the pose and reports stale 1 s after the last frame state") {
    basalt::Calibration<double> calib;
    dai::basalt_vio::ImuOdometry odom(calib);
    basalt::PoseVelBiasState<double> frame;
    odom.restart(frame, false);
    int64_t t = 0;
    while(t < 1000 * MS) {
        t += 5 * MS;
        REQUIRE(odom.add(restingSample(t)));
        REQUIRE_FALSE(odom.stale());  // exactly 1 s is not yet stale
    }
    REQUIRE(odom.add(restingSample(t + 5 * MS)));
    REQUIRE(odom.stale());
    const auto held = odom.pose();
    REQUIRE(held.t_ns == 1000 * MS);  // the sample past 1 s did not propagate
    odom.add(restingSample(t + 10 * MS));
    REQUIRE(odom.pose().t_ns == held.t_ns);

    frame.t_ns = t + 5 * MS;  // frames resume
    odom.restart(frame, false);
    REQUIRE_FALSE(odom.stale());
    REQUIRE(odom.pose().t_ns == t + 10 * MS);
}

TEST_CASE("ImuOdometry does not propagate a held (LOST) frame state") {
    basalt::Calibration<double> calib;
    dai::basalt_vio::ImuOdometry odom(calib);
    basalt::PoseVelBiasState<double> frame;
    odom.add(restingSample(5 * MS));
    odom.restart(frame, true);
    odom.add(restingSample(10 * MS));
    REQUIRE(odom.pose().t_ns == 0);
}

TEST_CASE("ImuOdometry replays at most 1 s after an old frame state") {
    basalt::Calibration<double> calib;
    dai::basalt_vio::ImuOdometry odom(calib);
    for(int k = 1; k <= 400; k++) odom.add(restingSample(5 * MS * k));
    odom.restart(basalt::PoseVelBiasState<double>(), false);
    REQUIRE(odom.stale());
    REQUIRE(odom.pose().t_ns == 1000 * MS);
}

TEST_CASE("ImuOdometry reports the rate at the frame, not the newest one") {
    basalt::Calibration<double> calib;
    dai::basalt_vio::ImuOdometry odom(calib);
    for(int k = 1; k <= 40; k++) {
        auto s = restingSample(5 * MS * k);
        s.gyro.z() = 0.01 * k;
        odom.add(s);
    }
    basalt::PoseVelBiasState<double> frame;
    frame.t_ns = 100 * MS;
    odom.restart(frame, false);
    REQUIRE(odom.frameAngularVelocity().z() == Catch::Approx(0.2));
    REQUIRE(odom.angularVelocity().z() == Catch::Approx(0.4));
}
