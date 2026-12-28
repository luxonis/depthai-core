#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "imgproc/Geometry.hpp"

namespace dai {
namespace detail {
using Matrix3x3f = std::array<std::array<float, 3>, 3>;
using Vector3f = std::array<float, 3>;

inline float roundedProduct(float a, float b) {
    return static_cast<float>(static_cast<double>(a) * static_cast<double>(b));
}

inline Matrix3x3f product(const Matrix3x3f& a, const Matrix3x3f& b) {
    Matrix3x3f out{};
    for(std::size_t i = 0; i < 3; ++i) {
        for(std::size_t j = 0; j < 3; ++j) {
            out[i][j] = roundedProduct(a[i][0], b[0][j]) + roundedProduct(a[i][1], b[1][j]) + roundedProduct(a[i][2], b[2][j]);
        }
    }
    return out;
}

inline Matrix3x3f productTransposedB(const Matrix3x3f& a, const Matrix3x3f& b) {
    Matrix3x3f out{};
    for(std::size_t i = 0; i < 3; ++i) {
        for(std::size_t j = 0; j < 3; ++j) {
            double sum = 0.0;
            for(std::size_t k = 0; k < 3; ++k) sum += static_cast<double>(a[i][k]) * static_cast<double>(b[j][k]);
            out[i][j] = static_cast<float>(sum);
        }
    }
    return out;
}

inline Vector3f productTransposedB(const Matrix3x3f& a, const Vector3f& row) {
    Vector3f out{};
    for(std::size_t i = 0; i < 3; ++i) {
        double sum = 0.0;
        for(std::size_t k = 0; k < 3; ++k) sum += static_cast<double>(a[i][k]) * static_cast<double>(row[k]);
        out[i] = static_cast<float>(sum);
    }
    return out;
}

inline Matrix3x3f transposed(const Matrix3x3f& m) {
    Matrix3x3f out{};
    for(std::size_t i = 0; i < 3; ++i)
        for(std::size_t j = 0; j < 3; ++j) out[i][j] = m[j][i];
    return out;
}

inline std::vector<double> doublesOf(const std::vector<float>& values) {
    return std::vector<double>(values.begin(), values.end());
}

inline std::vector<double> cameraValues(const Matrix3x3f& m) {
    return {m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]};
}

inline std::array<float, 16> combinedExtrinsics(const Matrix3x3f& r, const Vector3f& t) {
    return {r[0][0], r[0][1], r[0][2], t[0], r[1][0], r[1][1], r[1][2], t[1], r[2][0], r[2][1], r[2][2], t[2], 0.0f, 0.0f, 0.0f, 1.0f};
}

struct Vec3 {
    std::array<double, 3> v{};

    Vec3() = default;
    Vec3(double x, double y, double z) : v{x, y, z} {}
    Vec3(const std::array<double, 3>& values) : v(values) {}  // NOLINT(google-explicit-constructor): CameraParams::t
    operator std::array<double, 3>() const {                  // NOLINT(google-explicit-constructor)
        return v;
    }
    double& operator[](int i) {
        return v[static_cast<std::size_t>(i)];
    }
    double operator[](int i) const {
        return v[static_cast<std::size_t>(i)];
    }
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline Vec3 operator-(const Vec3& a) {
    return {-a[0], -a[1], -a[2]};
}
inline Vec3 operator*(const Vec3& a, double s) {
    return {a[0] * s, a[1] * s, a[2] * s};
}
inline Vec3 operator*(double s, const Vec3& a) {
    return a * s;
}
inline Vec3 operator/(const Vec3& a, double s) {
    return a * (1. / s);
}
inline Vec3& operator+=(Vec3& a, const Vec3& b) {
    return a = a + b;
}
inline Vec3& operator/=(Vec3& a, double s) {
    return a = a / s;
}

inline double dot(const Vec3& a, const Vec3& b) {
    double s = 0;
    for(int i = 0; i < 3; ++i) s += a[i] * b[i];
    return s;
}
inline Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double norm(const Vec3& a) {
    double s = 0;
    for(int i = 0; i < 3; ++i) s += a[i] * a[i];
    return std::sqrt(s);
}
inline Vec3 normalize(const Vec3& a) {
    const double n = norm(a);
    return a * (n ? 1. / n : 0.);
}

inline Vec3 mul(const imgproc::Mat3& m, const Vec3& v) {
    Vec3 out{};
    for(int i = 0; i < 3; ++i) {
        double s = 0;
        for(int k = 0; k < 3; ++k) s += m(i, k) * v[k];
        out[i] = s;
    }
    return out;
}
inline imgproc::Mat3 mul(const imgproc::Mat3& a, const imgproc::Mat3& b) {
    imgproc::Mat3 out;
    for(int i = 0; i < 3; ++i)
        for(int j = 0; j < 3; ++j) {
            double s = 0;
            for(int k = 0; k < 3; ++k) s += a(i, k) * b(k, j);
            out(i, j) = s;
        }
    return out;
}
inline Vec3 gemm(const imgproc::Mat3& m, const Vec3& v) {
    const imgproc::Mat3 column = m * imgproc::Mat3({v[0], 0, 0, v[1], 0, 0, v[2], 0, 0});
    return {column(0, 0), column(1, 0), column(2, 0)};
}
inline imgproc::Mat3 inverse(const imgproc::Mat3& m) {
    imgproc::Mat3 out;
    m.invert(out);
    return out;
}
inline imgproc::Mat3 toFloat(const imgproc::Mat3& m) {
    std::array<double, 9> v{};
    for(std::size_t i = 0; i < 9; ++i) v[i] = static_cast<float>(m.values()[i]);
    return imgproc::Mat3(v);
}
inline std::array<float, 9> toMat3f(const imgproc::Mat3& m) {
    std::array<float, 9> v{};
    for(std::size_t i = 0; i < 9; ++i) v[i] = static_cast<float>(m.values()[i]);
    return v;
}
}  // namespace detail
}  // namespace dai
