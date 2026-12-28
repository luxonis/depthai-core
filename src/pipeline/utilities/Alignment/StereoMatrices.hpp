#pragma once

#include <array>
#include <string>
#include <vector>

#include "imgproc/Geometry.hpp"
#include "utility/SmallMatrix.hpp"

namespace dai {
namespace detail {
struct RectificationMatrices {
    Matrix3x3f r1{}, r2{};
    Matrix3x3f k1{}, k2{};
};

RectificationMatrices computeRectificationMatrices(const Matrix3x3f& camera1,
                                                   const std::vector<float>& distortion1,
                                                   const Matrix3x3f& camera2,
                                                   const std::vector<float>& distortion2,
                                                   imgproc::Size size,
                                                   const Matrix3x3f& rotation,
                                                   const std::array<float, 3>& translation,
                                                   double alpha = -1.0,
                                                   imgproc::Size newSize = {});

imgproc::Mat3 toMat3(const Matrix3x3f& m);
Matrix3x3f toMatrix3x3f(const imgproc::Mat3& m);

std::string matToString(const float* values, int rows, int cols);
std::string matToString(const double* values, int rows, int cols);
std::string matToString(const Matrix3x3f& m);
std::string matToString(const imgproc::Mat3& m);
std::string matToString(const std::vector<float>& row);
}  // namespace detail
}  // namespace dai
