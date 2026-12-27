#include "StereoMatrices.hpp"

#include <cstddef>
#include <cstdio>

#include "imgproc/Calib.hpp"

namespace dai {
namespace detail {

namespace {

template <typename T>
std::string formatMatrix(const T* values, int rows, int cols, int digits) {
    if(rows <= 0 || cols <= 0) return "[]";
    std::string text = "[";
    char buffer[32];
    for(int r = 0; r < rows; ++r) {
        if(r > 0) text += "\n ";
        for(int c = 0; c < cols; ++c) {
            if(c > 0) text += ", ";
            std::snprintf(buffer, sizeof(buffer), "%.*g", digits, static_cast<double>(values[static_cast<std::size_t>(r) * cols + c]));
            text += buffer;
        }
        if(r + 1 < rows) text += ";";
    }
    return text + "]";
}

}  // namespace

std::string matToString(const float* values, int rows, int cols) {
    return formatMatrix(values, rows, cols, 8);
}

std::string matToString(const double* values, int rows, int cols) {
    return formatMatrix(values, rows, cols, 16);
}

std::string matToString(const Matrix3x3f& m) {
    return matToString(m[0].data(), 3, 3);
}

std::string matToString(const imgproc::Mat3& m) {
    return matToString(m.values().data(), 3, 3);
}

std::string matToString(const std::vector<float>& row) {
    return row.empty() ? "[]" : matToString(row.data(), 1, static_cast<int>(row.size()));
}

imgproc::Mat3 toMat3(const Matrix3x3f& m) {
    imgproc::Mat3 out;
    for(int r = 0; r < 3; ++r)
        for(int c = 0; c < 3; ++c) out(r, c) = static_cast<double>(m[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)]);
    return out;
}

Matrix3x3f toMatrix3x3f(const imgproc::Mat3& m) {
    Matrix3x3f out{};
    for(int r = 0; r < 3; ++r)
        for(int c = 0; c < 3; ++c) out[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] = static_cast<float>(m(r, c));
    return out;
}

RectificationMatrices computeRectificationMatrices(const Matrix3x3f& camera1,
                                                   const std::vector<float>& distortion1,
                                                   const Matrix3x3f& camera2,
                                                   const std::vector<float>& distortion2,
                                                   imgproc::Size size,
                                                   const Matrix3x3f& rotation,
                                                   const std::array<float, 3>& translation,
                                                   double alpha,
                                                   imgproc::Size newSize) {
    const auto s = imgproc::stereoRectify(toMat3(camera1),
                                          std::vector<double>(distortion1.begin(), distortion1.end()),
                                          toMat3(camera2),
                                          std::vector<double>(distortion2.begin(), distortion2.end()),
                                          size,
                                          toMat3(rotation),
                                          {translation[0], translation[1], translation[2]},
                                          alpha,
                                          newSize);
    const auto camera = [](const std::array<double, 12>& p) { return imgproc::Mat3({p[0], p[1], p[2], p[4], p[5], p[6], p[8], p[9], p[10]}); };
    return {toMatrix3x3f(s.r1), toMatrix3x3f(s.r2), toMatrix3x3f(camera(s.p1)), toMatrix3x3f(camera(s.p2))};
}

}  // namespace detail
}  // namespace dai
