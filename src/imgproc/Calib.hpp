#pragma once

#include <array>
#include <optional>
#include <utility>
#include <vector>

#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
void solveSvd(const std::vector<double>& a, const std::vector<double>& b, std::vector<double>& x);
void svdSolveZ(const std::vector<double>& a, std::array<double, 4>& x);

Mat3 rodriguesToMatrix(const std::array<double, 3>& rvec);
std::array<double, 3> rodriguesToVector(const Mat3& rotation);

struct UndistortParams {
    Mat3 camera;
    std::vector<double> distortion;
    std::optional<Mat3> rotation;
    std::vector<double> newCamera;
};

struct UndistortMaps {
    ImageView x, y;
    ImageView fixedXY, fixedFrac;
};

void initUndistortRectifyMap(const UndistortParams& params, const UndistortMaps& maps);

ConstImageView pointsView(const double* xy, std::size_t count);
ImageView pointsView(double* xy, std::size_t count);
ImageView pointsView(float* xy, std::size_t count);
void undistortPoints(const ConstImageView& src, const ImageView& dst, const Mat3& camera, const std::vector<double>& distortion, int iterations = 5);
void fisheyeUndistortPoints(const ConstImageView& src, const ImageView& dst, const Mat3& camera, const std::array<double, 4>& distortion);

using Quad = std::array<std::array<float, 2>, 4>;
Mat3 getPerspectiveTransform(const Quad& src, const Quad& dst);
void perspectiveTransform(const ConstImageView& src, const ImageView& dst, const Mat3& m);

struct StereoRectification {
    Mat3 r1, r2;
    std::array<double, 12> p1{}, p2{};
};
StereoRectification stereoRectify(const Mat3& camera1,
                                  const std::vector<double>& distortion1,
                                  const Mat3& camera2,
                                  const std::vector<double>& distortion2,
                                  Size size,
                                  const Mat3& rotation,
                                  const std::array<double, 3>& translation,
                                  double alpha = -1,
                                  Size newSize = {});
Mat3 getOptimalNewCameraMatrix(const Mat3& camera, const std::vector<double>& distortion, Size size, double alpha);

using Matrix3x3f = std::array<std::array<float, 3>, 3>;
bool invert(const Matrix3x3f& m, Matrix3x3f& out);
}  // namespace imgproc
}  // namespace dai
