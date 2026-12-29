#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/QR>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <opencv2/calib3d.hpp>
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
        discontinuity = false;
        if(!held) {
            for(const auto& s : samples) {
                integrate(s);
                if(discontinuity) break;
            }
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
        return discontinuity || (!samples.empty() && samples.back().tNs - frameTNs > MAX_AGE_NS);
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
        if(dt <= 0.0) return;
        if(dt > 0.2) {
            discontinuity = true;
            return;
        }
        stateTNs = s.tNs;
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
    bool discontinuity = false;
    Eigen::Vector3d pW = Eigen::Vector3d::Zero();
    Eigen::Quaterniond qWS = Eigen::Quaterniond::Identity();
    Eigen::Vector3d vW = Eigen::Vector3d::Zero();
    Eigen::Vector3d bg = Eigen::Vector3d::Zero();
    Eigen::Vector3d ba = Eigen::Vector3d::Zero();
    std::deque<ImuSample> samples;
};

struct DistortionSample {
    cv::Point2d ray;
    cv::Point2d pixel;
};

inline std::vector<DistortionSample> sampleVisibleRays(const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    if(width < 2 || height < 2 || !(fx > 0.0) || !(fy > 0.0)) return {};
    if(!std::all_of(rawDist.begin(), rawDist.end(), [](float value) { return std::isfinite(value); })) return {};

    const cv::Matx33d K(fx, 0, cx, 0, fy, cy, 0, 0, 1);
    std::array<double, 14> coefficients{};
    std::copy_n(rawDist.begin(), std::min(rawDist.size(), coefficients.size()), coefficients.begin());
    const cv::Mat dist = cv::Mat(coefficients).reshape(1, 1);
    constexpr int NX = 33;
    constexpr int NY = 21;
    std::vector<cv::Point2d> pixels;
    pixels.reserve(NX * NY);
    for(int y = 0; y < NY; ++y) {
        for(int x = 0; x < NX; ++x) {
            pixels.emplace_back(double(x) * (width - 1) / (NX - 1), double(y) * (height - 1) / (NY - 1));
        }
    }

    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels, rays, K, dist, cv::noArray(), cv::noArray(), {cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-8});
    std::vector<cv::Point3d> points;
    points.reserve(rays.size());
    for(const auto& ray : rays) points.emplace_back(ray.x, ray.y, 1.0);
    std::vector<cv::Point2d> reprojected;
    cv::projectPoints(points, cv::Vec3d{}, cv::Vec3d{}, K, dist, reprojected);

    std::vector<DistortionSample> samples;
    samples.reserve(pixels.size());
    for(size_t i = 0; i < pixels.size(); ++i) {
        if(!(cv::norm(reprojected[i] - pixels[i]) <= 0.01)) return {};
        samples.push_back({rays[i], pixels[i]});
    }
    return samples;
}

inline std::optional<std::tuple<std::array<double, 4>, double, double>> tryRefitRationalToEquidistant(
    const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    if(rawDist.size() > 3 && std::max(std::abs(rawDist[2]), std::abs(rawDist[3])) > 1e-3) return std::nullopt;
    for(size_t i = 8; i < rawDist.size(); ++i) {
        if(std::abs(rawDist[i]) > 1e-9) return std::nullopt;
    }
    const auto samples = sampleVisibleRays(rawDist, width, height, fx, fy, cx, cy);
    if(samples.empty()) return std::nullopt;
    const auto n = static_cast<Eigen::Index>(samples.size());
    Eigen::MatrixXd A(2 * n, 4);
    Eigen::VectorXd b(2 * n);
    double maxTheta = 0.0;
    for(Eigen::Index i = 0; i < n; ++i) {
        const auto& [ray, pixel] = samples[static_cast<size_t>(i)];
        const double r = std::hypot(ray.x, ray.y);
        const double theta = std::atan(r);
        const double theta2 = theta * theta;
        const double scale = r > 0.0 ? theta / r : 1.0;
        const Eigen::RowVector4d terms(theta2, theta2 * theta2, theta2 * theta2 * theta2, std::pow(theta2, 4));
        const double u = fx * ray.x * scale;
        const double v = fy * ray.y * scale;
        A.row(i) = u * terms;
        A.row(n + i) = v * terms;
        b(i) = pixel.x - cx - u;
        b(n + i) = pixel.y - cy - v;
        maxTheta = std::max(maxTheta, theta);
    }
    const Eigen::Vector4d k = A.colPivHouseholderQr().solve(b);
    const Eigen::VectorXd res = A * k - b;
    const double maxPx = (res.head(n).cwiseAbs2() + res.tail(n).cwiseAbs2()).maxCoeff();
    if(!res.allFinite() || maxPx > 0.2 * 0.2) return std::nullopt;
    constexpr double PI = 3.14159265358979323846;
    return std::make_tuple(std::array<double, 4>{k(0), k(1), k(2), k(3)}, std::sqrt(maxPx), maxTheta * 180.0 / PI);
}

inline std::optional<std::tuple<std::array<double, 4>, double, double>> tryRefitRationalToRadTan4(
    const std::vector<float>& rawDist, int width, int height, double fx, double fy, double cx, double cy) {
    if(rawDist.size() < 8 || std::max({std::abs(rawDist[5]), std::abs(rawDist[6]), std::abs(rawDist[7])}) <= 0.5) return std::nullopt;
    const auto samples = sampleVisibleRays(rawDist, width, height, fx, fy, cx, cy);
    if(samples.empty()) return std::nullopt;
    const auto n = static_cast<Eigen::Index>(samples.size());

    Eigen::MatrixXd A(2 * n, 4);
    Eigen::VectorXd b(2 * n);
    for(Eigen::Index i = 0; i < n; ++i) {
        const auto& [ray, pixel] = samples[static_cast<size_t>(i)];
        const double x = ray.x, y = ray.y;
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double xy2 = 2.0 * x * y;
        A.row(i) = fx * Eigen::RowVector4d(x * r2, x * r4, xy2, r2 + 2.0 * x * x);
        b(i) = pixel.x - cx - fx * x;
        A.row(n + i) = fy * Eigen::RowVector4d(y * r2, y * r4, r2 + 2.0 * y * y, xy2);
        b(n + i) = pixel.y - cy - fy * y;
    }
    const Eigen::Vector4d c = A.colPivHouseholderQr().solve(b);
    const Eigen::VectorXd res = A * c - b;
    const double maxPx = std::sqrt((res.head(n).cwiseAbs2() + res.tail(n).cwiseAbs2()).maxCoeff());
    if(!res.allFinite() || maxPx > 1.0 || std::max(std::abs(c(0)), std::abs(c(1))) > 1.0) return std::nullopt;
    const double rmsPx = std::sqrt(res.squaredNorm() / static_cast<double>(n));
    return std::make_tuple(std::array<double, 4>{c(0), c(1), c(2), c(3)}, rmsPx, maxPx);
}

}  // namespace okvis_slam
}  // namespace dai
