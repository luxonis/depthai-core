#pragma once
#include <cstring>
#include <map>

#include "../../../helpers/law_test.hpp"
#include "depthai/utility/matrixOps.hpp"
using cv::Matx33d;
using cv::Matx44d;
using Unit = dai::LengthUnit;
using Socket = dai::CameraBoardSocket;
using Cloud = dai::node::PointCloud;

inline constexpr std::pair<Unit, double> UNITS[] = {
    {Unit::MILLIMETER, 1}, {Unit::CENTIMETER, 0.1}, {Unit::METER, 0.001}, {Unit::INCH, 0.0393701}, {Unit::FOOT, 0.00328084}};

namespace {
Matx44d pose(Rand& r, double maxT) {
    const double x = r.real(-1, 1), y = r.real(-1, 1), z = r.real(-1, 1), angle = r.real(0.1, 3.14);
    const double norm = std::sqrt(x * x + y * y + z * z), rvec[3] = {x * angle / norm, y * angle / norm, z * angle / norm};
    const auto tx = static_cast<float>(r.real(1, maxT)), ty = static_cast<float>(r.real(1, maxT)), tz = static_cast<float>(r.real(1, maxT));
    const auto p = dai::matrix::createTransformationMatrix(dai::matrix::rvecToRotationMatrix(rvec), dai::Point3f(tx, ty, tz));
    return Matx44d(cv::Matx44f(&p[0][0]));
}
Mat4 toMat4(const Matx44d& m) {
    Mat4 out;
    for(int i = 0; i < 16; ++i) out[i / 4][i % 4] = static_cast<float>(m.val[i]);
    return out;
}
Matx44d scaled(Matx44d m, double unit) {
    for(int i = 0; i < 3; ++i) m(i, 3) *= unit;
    return m;
}
template <typename P>
cv::Vec3d xyzOf(const P& p) {
    return {static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z)};
}

struct Scene {
    static constexpr double PIXEL_CENTER = 0.5;
    int w, h;
    Matx33d lensMatrix, change;
    bool fisheye;
    std::vector<float> lens;
    cv::Mat depth, color;
    Scene(Rand& r, int width, int height)
        : w(width), h(height), fisheye(r.integer(0, 1)), depth(height, width, CV_16UC1), color(randomImage(r, width, height, CV_8UC3)) {
        const double size = r.real(0.5, 2), sx = r.integer(0, 1) ? size : -size, sy = r.real(0.5, 2), shiftX = r.real(-9, 9), shiftY = r.real(-9, 9);
        change = {sx, 0, shiftX, 0, sy, shiftY, 0, 0, 1};
        const double fx = std::copysign(r.real(80, 200), sx), cx = r.real(0, w), fy = r.real(80, 200), cy = r.real(0, h);
        lensMatrix = atPixelCenters().inv() * Matx33d(fx, 0, cx, 0, fy, cy, 0, 0, 1);
        if(r.integer(0, 3)) {
            const auto k1 = static_cast<float>(r.real(-0.1, 0.1)), k2 = static_cast<float>(r.real(-0.01, 0.01));
            const auto p1 = static_cast<float>(r.real(-5e-4, 5e-4)), p2 = static_cast<float>(r.real(-5e-4, 5e-4));
            lens = {k1, k2, p1, p2};
        }
        for(auto& d : cv::Mat_<uint16_t>(depth)) d = static_cast<uint16_t>(r.integer(0, 3) ? r.integer(1, 65535) : r.integer(0, 1) * 65535);
    }
    Matx33d atPixelCenters() const {
        const Matx33d toCorner(1, 0, PIXEL_CENTER, 0, 1, PIXEL_CENTER, 0, 0, 1), toCenter(1, 0, -PIXEL_CENTER, 0, 1, -PIXEL_CENTER, 0, 0, 1);
        return toCenter * change * toCorner;
    }
    Matx33d cameraMatrix() const {
        return atPixelCenters() * lensMatrix;
    }
    cv::Vec2d project(const cv::Vec3d& p) const {
        const double x = p[0] / p[2], y = p[1] / p[2], r2 = x * x + y * y, t = std::atan(std::sqrt(r2));
        const auto c = [&](size_t i) { return lens.empty() ? 0. : static_cast<double>(lens[i]); };
        cv::Vec3d d(x, y, 1);
        if(!lens.empty() && fisheye) {
            const double scale =
                r2 == 0 ? 1 : t * (1 + c(0) * std::pow(t, 2) + c(1) * std::pow(t, 4) + c(2) * std::pow(t, 6) + c(3) * std::pow(t, 8)) / std::sqrt(r2);
            d = {x * scale, y * scale, 1};
        } else {
            const double radial = 1 + c(0) * r2 + c(1) * r2 * r2;
            d = {x * radial + 2 * c(2) * x * y + c(3) * (r2 + 2 * x * x), y * radial + c(2) * (r2 + 2 * y * y) + 2 * c(3) * x * y, 1};
        }
        const auto px = cameraMatrix() * d;
        return {px[0] / px[2], px[1] / px[2]};
    }
    template <typename P>
    int wrongPoints(
        const std::vector<P>& points, size_t& i, const Matx44d& cameraToCloud, double unit, bool organized, double low = 0, double high = 65535) const {
        const Matx44d back = cameraToCloud.inv();
        const double shift = std::hypot(cameraToCloud(0, 3), cameraToCloud(1, 3), cameraToCloud(2, 3));
        int wrong = 0;
        for(int y = 0; y < h; ++y)
            for(int x = 0; x < w; ++x) {
                const int d = depth.at<uint16_t>(y, x);
                const bool valid = d > 0 && d >= low && d <= high;
                if(!valid && !organized) continue;
                if(i >= points.size()) return w * h;
                const P& p = points[i++];
                bool ok = p.x == 0 && p.y == 0 && p.z == 0 && !std::signbit(p.x) && !std::signbit(p.y);
                if(valid) {
                    const auto xyz = xyzOf(p);
                    const auto moved = back * cv::Vec4d(xyz[0], xyz[1], xyz[2], 1);
                    const cv::Vec3d q(moved[0], moved[1], moved[2]);
                    const auto px = project(q);
                    const double tol = 16 * 6e-8 * (cv::norm(moved) + shift);
                    const double tolPx = 200 * (2 * tol / (d * unit) + 16 * 6e-8);
                    ok = std::abs(q[2] - d * unit) <= tol && std::abs(px[0] - x) <= tolPx && std::abs(px[1] - y) <= tolPx;
                }
                if constexpr(std::is_same_v<P, dai::Point3fRGBA>) {
                    const auto& c = color.at<cv::Vec3b>(y, x);
                    ok = ok && p.r == c[0] && p.g == c[1] && p.b == c[2] && p.a == 255;
                }
                wrong += !ok;
            }
        return wrong;
    }
};

struct VoxelModel {
    struct Cell {
        cv::Vec3d sum;
        cv::Vec3d rgb;
        int count = 0;
    };
    std::map<std::array<double, 3>, Cell> cells;
    template <typename P>
    static void sort(std::vector<P>& p) {
        std::sort(p.begin(), p.end(), [](const P& a, const P& b) { return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z); });
    }
    template <typename P>
    VoxelModel& add(const std::vector<P>& points, float edge) {
        const auto size = static_cast<double>(edge);
        for(const auto& p : points) {
            if(!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
            const auto xyz = xyzOf(p);
            auto& c = cells[{std::floor(xyz[0] / size), std::floor(xyz[1] / size), std::floor(xyz[2] / size)}];
            c.sum += xyz;
            if constexpr(std::is_same_v<P, dai::Point3fRGBA>) c.rgb += cv::Vec3d(p.r, p.g, p.b);
            ++c.count;
        }
        return *this;
    }
    template <typename P>
    std::vector<P> centroids() const {
        std::vector<P> out;
        for(const auto& cell : cells) {
            const Cell& c = cell.second;
            const auto mean = [&](const cv::Vec3d& v, int axis) { return v[axis] / c.count; };
            P p;
            p.x = static_cast<float>(mean(c.sum, 0)), p.y = static_cast<float>(mean(c.sum, 1)), p.z = static_cast<float>(mean(c.sum, 2));
            if constexpr(std::is_same_v<P, dai::Point3fRGBA>)
                p.r = static_cast<uint8_t>(std::floor(mean(c.rgb, 0) + 0.5)), p.g = static_cast<uint8_t>(std::floor(mean(c.rgb, 1) + 0.5)),
                p.b = static_cast<uint8_t>(std::floor(mean(c.rgb, 2) + 0.5));
            out.push_back(p);
        }
        sort(out);
        return out;
    }
};
template <typename P>
bool sameBytes(const std::vector<P>& a, const std::vector<P>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(P)) == 0);
}
}  // namespace
