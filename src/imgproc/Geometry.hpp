#pragma once

#include <array>
#include <cstddef>

namespace dai {
namespace imgproc {
enum class Border : int { Constant = 0, Reflect = 2 };

enum class Interp : int { Nearest = 0, Linear = 1, Cubic = 2, Area = 3, LinearExact = 5 };

struct Size {
    int width = 0;
    int height = 0;

    bool empty() const {
        return width <= 0 || height <= 0;
    }
    bool operator==(const Size& o) const {
        return width == o.width && height == o.height;
    }
    bool operator!=(const Size& o) const {
        return !(*this == o);
    }
};

struct PointI {
    int x = 0;
    int y = 0;
};

struct PointF {
    float x = 0.0f;
    float y = 0.0f;
};

struct RectI {
    int x = 0;
    int y = 0;
    int width = 0;
    int height = 0;

    bool empty() const {
        return width <= 0 || height <= 0;
    }
    Size size() const {
        return {width, height};
    }
    bool operator==(const RectI& o) const {
        return x == o.x && y == o.y && width == o.width && height == o.height;
    }
    RectI intersect(const RectI& o) const;
    RectI unite(const RectI& o) const;
    RectI offset(const PointI& d) const {
        return {x + d.x, y + d.y, width, height};
    }
};

class Mat3 {
   public:
    Mat3() = default;
    explicit Mat3(const std::array<double, 9>& values) : m(values) {}

    static Mat3 identity() {
        return Mat3({1, 0, 0, 0, 1, 0, 0, 0, 1});
    }
    double operator()(int row, int col) const {
        return m[static_cast<std::size_t>(row) * 3 + static_cast<std::size_t>(col)];
    }
    double& operator()(int row, int col) {
        return m[static_cast<std::size_t>(row) * 3 + static_cast<std::size_t>(col)];
    }
    const std::array<double, 9>& values() const {
        return m;
    }
    bool operator==(const Mat3& o) const {
        return m == o.m;
    }

    Mat3 operator*(const Mat3& o) const;
    Mat3 transposed() const;
    bool invert(Mat3& out) const;

   private:
    std::array<double, 9> m{};
};
}  // namespace imgproc
}  // namespace dai
