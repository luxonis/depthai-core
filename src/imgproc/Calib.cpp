#include "imgproc/Calib.hpp"

#include <dai_imgproc.h>

#include <stdexcept>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

void solveSvd(const std::vector<double>& a, const std::vector<double>& b, std::vector<double>& x) {
    const auto size = [](const std::vector<double>& v) { return static_cast<std::uint32_t>(v.size()); };
    check(dai_calib_solve_svd(a.data(), size(a), b.data(), size(b), x.data(), size(x)), "solveSvd");
}

void svdSolveZ(const std::vector<double>& a, std::array<double, 4>& x) {
    check(dai_calib_svd_solve_z(a.data(), static_cast<std::uint32_t>(a.size() / 4), x.data()), "svdSolveZ");
}

Mat3 rodriguesToMatrix(const std::array<double, 3>& rvec) {
    std::array<double, 9> m{};
    check(dai_calib_rodrigues_to_matrix(rvec.data(), m.data()), "rodriguesToMatrix");
    return Mat3(m);
}

std::array<double, 3> rodriguesToVector(const Mat3& rotation) {
    std::array<double, 3> v{};
    check(dai_calib_rodrigues_to_vector(rotation.values().data(), v.data()), "rodriguesToVector");
    return v;
}

namespace {

const DaiImage* optional(const ConstImageView& v) {
    return v.empty() ? nullptr : v.abi();
}

}  // namespace

void initUndistortRectifyMap(const UndistortParams& params, const UndistortMaps& maps) {
    if(params.newCamera.size() != 9) throw std::runtime_error("dai::imgproc::initUndistortRectifyMap: the new camera matrix is not 3x3");
    check(dai_calib_init_undistort_rectify_map(params.camera.values().data(),
                                               params.distortion.data(),
                                               static_cast<std::int32_t>(params.distortion.size()),
                                               params.rotation ? params.rotation->values().data() : nullptr,
                                               params.newCamera.data(),
                                               optional(maps.x),
                                               optional(maps.y),
                                               optional(maps.fixedXY),
                                               optional(maps.fixedFrac)),
          "initUndistortRectifyMap");
}

ConstImageView pointsView(const double* xy, std::size_t count) {
    return ConstImageView::wrap(xy, count * 16, static_cast<int>(count), 1, static_cast<std::int64_t>(count) * 16, Elem::F64, 2);
}

ImageView pointsView(double* xy, std::size_t count) {
    return ImageView::wrap(xy, count * 16, static_cast<int>(count), 1, static_cast<std::int64_t>(count) * 16, Elem::F64, 2);
}

ImageView pointsView(float* xy, std::size_t count) {
    return ImageView::wrap(xy, count * 8, static_cast<int>(count), 1, static_cast<std::int64_t>(count) * 8, Elem::F32, 2);
}

void undistortPoints(const ConstImageView& src, const ImageView& dst, const Mat3& camera, const std::vector<double>& distortion, int iterations) {
    check(dai_calib_undistort_points(src.abi(), dst.abi(), camera.values().data(), distortion.data(), static_cast<std::int32_t>(distortion.size()), iterations),
          "undistortPoints");
}

void fisheyeUndistortPoints(const ConstImageView& src, const ImageView& dst, const Mat3& camera, const std::array<double, 4>& distortion) {
    check(dai_calib_fisheye_undistort_points(src.abi(), dst.abi(), camera.values().data(), distortion.data()), "fisheyeUndistortPoints");
}

Mat3 getPerspectiveTransform(const Quad& src, const Quad& dst) {
    std::array<double, 9> m{};
    check(dai_calib_get_perspective_transform(src[0].data(), dst[0].data(), m.data()), "getPerspectiveTransform");
    return Mat3(m);
}

void perspectiveTransform(const ConstImageView& src, const ImageView& dst, const Mat3& m) {
    check(dai_calib_perspective_transform(src.abi(), dst.abi(), m.values().data()), "perspectiveTransform");
}

StereoRectification stereoRectify(const Mat3& camera1,
                                  const std::vector<double>& distortion1,
                                  const Mat3& camera2,
                                  const std::vector<double>& distortion2,
                                  Size size,
                                  const Mat3& rotation,
                                  const std::array<double, 3>& translation,
                                  double alpha,
                                  Size newSize) {
    StereoRectification out;
    std::array<double, 9> r1{}, r2{};
    check(dai_calib_stereo_rectify(camera1.values().data(),
                                   distortion1.data(),
                                   static_cast<std::int32_t>(distortion1.size()),
                                   camera2.values().data(),
                                   distortion2.data(),
                                   static_cast<std::int32_t>(distortion2.size()),
                                   size.width,
                                   size.height,
                                   rotation.values().data(),
                                   translation.data(),
                                   alpha,
                                   newSize.width,
                                   newSize.height,
                                   r1.data(),
                                   r2.data(),
                                   out.p1.data(),
                                   out.p2.data()),
          "stereoRectify");
    out.r1 = Mat3(r1);
    out.r2 = Mat3(r2);
    return out;
}

Mat3 getOptimalNewCameraMatrix(const Mat3& camera, const std::vector<double>& distortion, Size size, double alpha) {
    std::array<double, 9> m{};
    check(dai_calib_get_optimal_new_camera_matrix(
              camera.values().data(), distortion.data(), static_cast<std::int32_t>(distortion.size()), size.width, size.height, alpha, m.data()),
          "getOptimalNewCameraMatrix");
    return Mat3(m);
}

bool invert(const Matrix3x3f& m, Matrix3x3f& out) {
    Mat3 in, inverse;
    for(int i = 0; i < 9; ++i) in(i / 3, i % 3) = m[i / 3][i % 3];
    const bool ok = in.invert(inverse);
    for(int i = 0; i < 9; ++i) out[i / 3][i % 3] = static_cast<float>(inverse(i / 3, i % 3));
    return ok;
}

}  // namespace imgproc
}  // namespace dai
