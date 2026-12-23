#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>
#include <tuple>
#include <vector>

namespace dai {
namespace okvis_slam {

struct ImuSample {
    int64_t tNs = 0;
    Eigen::Vector3d accel = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
};

class OkvisImuOdometry {
   public:
    static constexpr int64_t MAX_AGE_NS = 1'000'000'000;
    static constexpr size_t MAX_SAMPLES = 2000;

    explicit OkvisImuOdometry(double gravity = 9.81007) : g(gravity) {}

    void setGravity(double gravity) {
        g = gravity;
    }

    void restart(int64_t tNs, const Eigen::Isometry3d& T_ws, const Eigen::Vector3d& v_w, const Eigen::Vector3d& b_g, const Eigen::Vector3d& b_a, bool hold) {
        while(!samples.empty() && samples.front().tNs <= tNs) samples.pop_front();
        stateTNs = frameTNs = tNs;
        pW = T_ws.translation();
        qWS = Eigen::Quaterniond(T_ws.linear()).normalized();
        vW = v_w;
        bg = b_g;
        ba = b_a;
        held = hold;
        if(!held) {
            for(const auto& s : samples) integrate(s);
        }
    }

    bool add(const ImuSample& s) {
        samples.push_back(s);
        if(samples.size() > MAX_SAMPLES) samples.pop_front();
        if(frameTNs < 0) return false;
        if(!held && !stale() && s.tNs > stateTNs) integrate(s);
        return true;
    }

    bool stale() const {
        return !samples.empty() && samples.back().tNs - frameTNs > MAX_AGE_NS;
    }

    int64_t timestampNs() const {
        return stateTNs;
    }

    Eigen::Isometry3d pose() const {
        Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
        T.linear() = qWS.toRotationMatrix();
        T.translation() = pW;
        return T;
    }

    Eigen::Vector3d velocity() const {
        return vW;
    }

    Eigen::Vector3d angularVelocity() const {
        return samples.empty() ? Eigen::Vector3d::Zero() : Eigen::Vector3d(samples.back().gyro - bg);
    }

   private:
    void integrate(const ImuSample& s) {
        const double dt = static_cast<double>(s.tNs - stateTNs) * 1e-9;
        stateTNs = s.tNs;
        if(dt <= 0.0 || dt > 0.2) return;
        const Eigen::Vector3d omega = s.gyro - bg;
        const Eigen::Vector3d accBody = s.accel - ba;
        const double theta = omega.norm() * dt;
        Eigen::Quaterniond dq = Eigen::Quaterniond::Identity();
        Eigen::Quaterniond dqHalf = Eigen::Quaterniond::Identity();
        if(theta > 1e-12) {
            const Eigen::Vector3d axis = omega / omega.norm();
            dq = Eigen::Quaterniond(Eigen::AngleAxisd(theta, axis));
            dqHalf = Eigen::Quaterniond(Eigen::AngleAxisd(0.5 * theta, axis));
        }
        const Eigen::Matrix3d Rmid = (qWS * dqHalf).normalized().toRotationMatrix();
        const Eigen::Vector3d accW = Rmid * accBody + Eigen::Vector3d(0.0, 0.0, -g);
        pW += vW * dt + 0.5 * accW * dt * dt;
        vW += accW * dt;
        qWS = (qWS * dq).normalized();
    }

    double g = 9.81007;
    int64_t frameTNs = -1;
    int64_t stateTNs = -1;
    bool held = false;
    Eigen::Vector3d pW = Eigen::Vector3d::Zero();
    Eigen::Quaterniond qWS = Eigen::Quaterniond::Identity();
    Eigen::Vector3d vW = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    std::deque<ImuSample> samples;
};

inline std::optional<std::tuple<std::array<double, 4>, double, double>> tryRefitRationalToEquidistant(
    const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    constexpr std::array<double, 7> FIT_LIMITS_DEG = {75.0, 72.5, 70.0, 67.5, 65.0, 62.5, 60.0};
    constexpr double FIT_MAX_ERROR_PX = 0.2;
    constexpr int NUM_SAMPLES = 3000;
    constexpr double PI = 3.14159265358979323846;

    std::array<double, 8> d{};
    for(size_t i = 0; i < std::min<size_t>(rawDist.size(), 8); ++i) d[i] = static_cast<double>(rawDist[i]);
    if(std::max(std::abs(d[2]), std::abs(d[3])) > 1e-3) return std::nullopt;
    for(size_t i = 8; i < rawDist.size(); ++i) {
        if(std::abs(static_cast<double>(rawDist[i])) > 1e-9) return std::nullopt;
    }

    const double k1 = d[0], k2 = d[1], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
    double rCorner = 0.0;
    for(double u : {0.0, static_cast<double>(width)}) {
        for(double v : {0.0, static_cast<double>(height)}) {
            rCorner = std::max(rCorner, std::hypot((u - cx) / fx, (v - cy) / fy));
        }
    }
    const double fMax = std::max(fx, fy);

    for(double limitDeg : FIT_LIMITS_DEG) {
        const double limitRad = limitDeg * PI / 180.0;
        std::vector<double> thetas;
        std::vector<double> rds;
        thetas.reserve(NUM_SAMPLES);
        rds.reserve(NUM_SAMPLES);
        double prevRd = 0.0;
        for(int i = 0; i < NUM_SAMPLES; ++i) {
            const double th = 1e-3 + (limitRad - 1e-3) * static_cast<double>(i) / static_cast<double>(NUM_SAMPLES - 1);
            const double t = std::tan(th);
            const double r2 = t * t;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
            if(den <= 0.0) break;
            const double rd = t * (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / den;
            if(rd <= prevRd || rd > rCorner) break;
            prevRd = rd;
            thetas.push_back(th);
            rds.push_back(rd);
        }
        const Eigen::Index n = static_cast<Eigen::Index>(thetas.size());
        if(n < 100) continue;

        Eigen::MatrixXd A(n, 4);
        Eigen::VectorXd b(n);
        for(Eigen::Index i = 0; i < n; ++i) {
            const double th = thetas[static_cast<size_t>(i)];
            const double th2 = th * th;
            const double th3 = th2 * th;
            A(i, 0) = th3;
            A(i, 1) = th3 * th2;
            A(i, 2) = th3 * th2 * th2;
            A(i, 3) = th3 * th2 * th2 * th2;
            b(i) = rds[static_cast<size_t>(i)] - th;
        }
        const Eigen::Vector4d k = A.colPivHouseholderQr().solve(b);
        const double errPx = (A * k - b).cwiseAbs().maxCoeff() * fMax;
        if(errPx <= FIT_MAX_ERROR_PX) {
            const double fovDeg = thetas.back() * 180.0 / PI;
            return std::make_tuple(std::array<double, 4>{k(0), k(1), k(2), k(3)}, errPx, fovDeg);
        }
    }
    return std::nullopt;
}

inline std::optional<std::tuple<std::array<double, 4>, double, double>> tryRefitRationalToRadTan4(
    const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    if(rawDist.size() < 8 || fx <= 0.0 || fy <= 0.0 || width <= 0 || height <= 0) return std::nullopt;
    std::array<double, 8> d{};
    for(size_t i = 0; i < 8; ++i) d[i] = static_cast<double>(rawDist[i]);
    const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4], k4 = d[5], k5 = d[6], k6 = d[7];
    if(std::max({std::abs(k4), std::abs(k5), std::abs(k6)}) <= 0.5) return std::nullopt;

    constexpr int NX = 33;
    constexpr int NY = 21;
    std::vector<std::array<double, 4>> samples;
    samples.reserve(NX * NY);
    for(int iy = 0; iy < NY; ++iy) {
        const double v = static_cast<double>(iy) * static_cast<double>(height - 1) / static_cast<double>(NY - 1);
        const double y = (v - cy) / fy;
        for(int ix = 0; ix < NX; ++ix) {
            const double u = static_cast<double>(ix) * static_cast<double>(width - 1) / static_cast<double>(NX - 1);
            const double x = (u - cx) / fx;
            const double r2 = x * x + y * y;
            const double r4 = r2 * r2;
            const double r6 = r4 * r2;
            const double den = 1.0 + k4 * r2 + k5 * r4 + k6 * r6;
            if(den <= 0.05) continue;
            const double radial = (1.0 + k1 * r2 + k2 * r4 + k3 * r6) / den;
            const double xy2 = 2.0 * x * y;
            const double xd = x * radial + xy2 * p1 + p2 * (r2 + 2.0 * x * x);
            const double yd = y * radial + p1 * (r2 + 2.0 * y * y) + xy2 * p2;
            if(!std::isfinite(xd) || !std::isfinite(yd)) continue;
            samples.push_back({x, y, xd, yd});
        }
    }
    const Eigen::Index n = static_cast<Eigen::Index>(samples.size());
    if(n < 200) return std::nullopt;

    Eigen::MatrixXd A(2 * n, 4);
    Eigen::VectorXd b(2 * n);
    for(Eigen::Index i = 0; i < n; ++i) {
        const auto& s = samples[static_cast<size_t>(i)];
        const double x = s[0], y = s[1], xd = s[2], yd = s[3];
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double xy2 = 2.0 * x * y;
        A(i, 0) = x * r2;
        A(i, 1) = x * r4;
        A(i, 2) = xy2;
        A(i, 3) = r2 + 2.0 * x * x;
        b(i) = xd - x;
        A(n + i, 0) = y * r2;
        A(n + i, 1) = y * r4;
        A(n + i, 2) = r2 + 2.0 * y * y;
        A(n + i, 3) = xy2;
        b(n + i) = yd - y;
    }
    const Eigen::Vector4d c = A.colPivHouseholderQr().solve(b);
    if(!c.allFinite() || std::max(std::abs(c(0)), std::abs(c(1))) > 1.0) return std::nullopt;
    const Eigen::VectorXd res = A * c - b;
    const double fMax = std::max(fx, fy);
    const double rmsPx = std::sqrt(res.squaredNorm() / static_cast<double>(n)) * fMax;
    const double maxPx = res.cwiseAbs().maxCoeff() * fMax;
    if(rmsPx > 2.5) return std::nullopt;
    return std::make_tuple(std::array<double, 4>{c(0), c(1), c(2), c(3)}, rmsPx, maxPx);
}

}  // namespace okvis_slam
}  // namespace dai
