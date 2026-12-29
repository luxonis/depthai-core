#include "imgproc/Calib.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using ip::Elem;

const ip::Mat3 camera1({812.5, 0, 331.25, 0, 805.75, 241.5, 0, 0, 1});
const ip::Mat3 camera2({790.25, 0, 318.75, 0, 792.5, 236.25, 0, 0, 1});
const std::vector<double> newCamera{700.5, 0, 320.25, 0, 700.5, 240.75, 0, 0, 1};
const double coefficients[14] = {-0.28, 0.09, 0.0012, -0.0007, -0.011, 0.0021, 0.0009, 0.0003, 0.0005, -0.0002, 0.0003, 0.0001, 0.012, -0.018};

std::vector<double> distortion(int n) {
    return {coefficients, coefficients + n};
}

ip::Mat3 rotation() {
    const double w = 1, x = 0.01, y = -0.02, z = 0.005, n = std::sqrt(w * w + x * x + y * y + z * z);
    const double a = w / n, b = x / n, c = y / n, d = z / n;
    return ip::Mat3({a * a + b * b - c * c - d * d,
                     2 * (b * c - a * d),
                     2 * (b * d + a * c),
                     2 * (b * c + a * d),
                     a * a - b * b + c * c - d * d,
                     2 * (c * d - a * b),
                     2 * (b * d - a * c),
                     2 * (c * d + a * b),
                     a * a - b * b - c * c + d * d});
}

template <typename T>
void add(golden::Result& r, const T* values, std::size_t count) {
    r.add(values, count * sizeof(T), sizeof(T) == 8 ? Elem::F64 : sizeof(T) == 4 ? Elem::F32 : Elem::U8);
}

golden::Result invert3(ip::Matrix3x3f m) {
    ip::Matrix3x3f out{};
    const double ok = ip::invert(m, out) ? 1.0 : 0.0;
    golden::Result r;
    add(r, &ok, 1);
    add(r, out[0].data(), 9);
    return r;
}

std::vector<double> matrix(int rows, int cols) {
    std::vector<double> m(static_cast<std::size_t>(rows * cols));
    for(int i = 0; i < rows; ++i)
        for(int j = 0; j < cols; ++j)
            m[static_cast<std::size_t>(i) * static_cast<std::size_t>(cols) + static_cast<std::size_t>(j)] =
                ((i * 7 + j * 3) % 11 - 5) / 4.0 + (i == j ? 1.5 : 0.0);
    return m;
}

golden::Result solveSvd() {
    auto a = matrix(17, 8), b = matrix(17, 1);
    std::vector<double> x(8);
    ip::solveSvd(a, b, x);
    golden::Result r;
    add(r, x.data(), x.size());
    return r;
}

golden::Result svdSolveZ() {
    auto a = matrix(12, 4);
    std::array<double, 4> z{};
    ip::svdSolveZ(a, z);
    golden::Result r;
    add(r, z.data(), z.size());
    return r;
}

enum class MapForm { XY, Interleaved, Fixed };

golden::Result undistortMap(MapForm form, int n, bool rotate, int width, int height) {
    const ip::UndistortParams params{camera1, distortion(n), rotate ? std::optional<ip::Mat3>(rotation()) : std::nullopt, newCamera};
    golden::Result r;
    golden::Plane a(width, height, form == MapForm::XY ? 1 : 2, form == MapForm::Fixed ? Elem::S16 : Elem::F32, 8, 3);
    golden::Plane b(width, height, 1, form == MapForm::Fixed ? Elem::U16 : Elem::F32, 4, 4);
    const auto outsideA = a.outside(), outsideB = b.outside();
    ip::UndistortMaps maps;
    if(form == MapForm::Fixed) {
        maps.fixedXY = a.view();
        maps.fixedFrac = b.view();
    } else {
        maps.x = a.view();
        if(form == MapForm::XY) maps.y = b.view();
    }
    ip::initUndistortRectifyMap(params, maps);
    r.add(a, outsideA);
    if(form != MapForm::Interleaved) r.add(b, outsideB);
    return r;
}

std::vector<double> points(int count) {
    std::vector<double> xy;
    for(int i = 0; i < count; ++i) {
        xy.push_back(i % 9 == 4 ? std::numeric_limits<double>::quiet_NaN() : i % 13 == 6 ? 1e7 : (i * 37) % 641 - 0.25);
        xy.push_back(i % 11 == 3 ? -std::numeric_limits<double>::infinity() : (i * 53) % 481 + 0.5);
    }
    return xy;
}

template <typename T>
golden::Result undistortPoints(bool fisheye, int n, int iterations, int count) {
    const auto in64 = points(count);
    std::vector<T> in(in64.begin(), in64.end()), out(in.size());
    if(fisheye)
        ip::fisheyeUndistortPoints(ip::pointsView(in.data(), in.size() / 2), ip::pointsView(out.data(), out.size() / 2), camera1, {0.08, -0.03, 0.004, -0.001});
    else
        ip::undistortPoints(ip::pointsView(in.data(), in.size() / 2), ip::pointsView(out.data(), out.size() / 2), camera1, distortion(n), iterations);
    golden::Result r;
    add(r, out.data(), out.size());
    return r;
}

golden::Result perspective() {
    const ip::Quad s{{{10.5f, 20.25f}, {600.f, 15.f}, {630.5f, 470.f}, {5.f, 460.75f}}}, d{{{0.f, 0.f}, {640.f, 0.f}, {640.f, 480.f}, {0.f, 480.f}}};
    const auto m = ip::getPerspectiveTransform(s, d);
    golden::Result r;
    add(r, m.values().data(), 9);
    auto pts = points(10);
    std::vector<double> out(pts.size());
    ip::perspectiveTransform(ip::pointsView(pts.data(), 10), ip::pointsView(out.data(), 10), m);
    add(r, out.data(), out.size());
    golden::Plane map(33, 17, 2, Elem::F32, 8, 5), mapped(33, 17, 2, Elem::F32, 0, 6);
    for(int y = 0; y < map.height; ++y)
        for(int x = 0; x < map.width; ++x) {
            reinterpret_cast<float*>(map.row(y))[2 * x] = 19.5f * static_cast<float>(x);
            reinterpret_cast<float*>(map.row(y))[2 * x + 1] = 28.25f * static_cast<float>(y);
        }
    const auto outside = mapped.outside();
    ip::perspectiveTransform(map.view(), mapped.view(), m);
    r.add(mapped, outside);
    return r;
}

golden::Result stereo(bool vertical, double alpha = -1, ip::Size newSize = {}) {
    const std::array<double, 3> t = vertical ? std::array<double, 3>{0.31, -7.5, 0.22} : std::array<double, 3>{-7.5, 0.31, 0.22};
    const auto R = rotation();
    const auto s = ip::stereoRectify(camera1, distortion(5), camera2, vertical ? std::vector<double>{} : distortion(8), {1280, 800}, R, t, alpha, newSize);
    golden::Result r;
    add(r, s.r1.values().data(), 9);
    add(r, s.r2.values().data(), 9);
    add(r, s.p1.data(), 12);
    add(r, s.p2.data(), 12);
    return r;
}

golden::Result optimal(int n, double alpha) {
    const auto m = ip::getOptimalNewCameraMatrix(camera1, distortion(n), {1280, 800}, alpha);
    golden::Result r;
    add(r, m.values().data(), 9);
    return r;
}

golden::Result rodrigues(const std::array<double, 3>& v, const std::array<double, 9>& m) {
    golden::Result r;
    add(r, ip::rodriguesToMatrix(v).values().data(), 9);
    add(r, ip::rodriguesToVector(ip::Mat3(m)).data(), 3);
    return r;
}

const std::vector<golden::Case> cases = {
    {"calib/invert3/regular", [] { return invert3({{{2, -1, 0.5}, {0.25, 3, -1.5}, {1, 0.75, 4}}}); }},
    {"calib/invert3/singular", [] { return invert3({{{1, 2, 3}, {2, 4, 6}, {1, 1, 1}}}); }},
    {"calib/solve_svd/17x8", solveSvd},
    {"calib/svd_solve_z/12x4", svdSolveZ},
    {"calib/undistort_map/xy/d5/r1/33x17", [] { return undistortMap(MapForm::XY, 5, true, 33, 17); }},
    {"calib/undistort_map/xy/d0/r0/7x5", [] { return undistortMap(MapForm::XY, 0, false, 7, 5); }},
    {"calib/undistort_map/interleaved/d8/r1/40x30", [] { return undistortMap(MapForm::Interleaved, 8, true, 40, 30); }},
    {"calib/undistort_map/fixed/d4/r0/1x1", [] { return undistortMap(MapForm::Fixed, 4, false, 1, 1); }},
    {"calib/undistort_map/fixed/d12/r1/64x48", [] { return undistortMap(MapForm::Fixed, 12, true, 64, 48); }},
    {"calib/undistort_map/xy/d8/r1/1280x800", [] { return undistortMap(MapForm::XY, 8, true, 1280, 800); }},
    {"calib/undistort_points/f64/d5/i5/70", [] { return undistortPoints<double>(false, 5, 5, 70); }},
    {"calib/undistort_points/f32/d8/i30/37", [] { return undistortPoints<float>(false, 8, 30, 37); }},
    {"calib/undistort_points/f64/d0/i5/9", [] { return undistortPoints<double>(false, 0, 5, 9); }},
    {"calib/undistort_points/f64/d12/i5/4000", [] { return undistortPoints<double>(false, 12, 5, 4000); }},
    {"calib/perspective", perspective},
    {"calib/optimal/d5/a0", [] { return optimal(5, 0.0); }},
    {"calib/optimal/d8/a0.5", [] { return optimal(8, 0.5); }},
};

const std::vector<golden::Case> libmCases = {
    {"calib/rodrigues/a", [] { return rodrigues({0.1, -0.2, 0.3}, rotation().values()); }},
    {"calib/rodrigues/small", [] { return rodrigues({1e-9, 2e-9, -1e-9}, {1, 0, 0, 0, 1, 0, 0, 0, 1}); }},
    {"calib/rodrigues/half_turn", [] { return rodrigues({3.141592653589793, 0, 0}, {1, 0, 0, 0, -1, 0, 0, 0, -1}); }},
    {"calib/rodrigues/out_of_range", [] { return rodrigues({0, 0, 0}, {100, 0, 0, 0, 1, 0, 0, 0, 1}); }},
    {"calib/undistort_map/xy/d14/r1/64x48", [] { return undistortMap(MapForm::XY, 14, true, 64, 48); }},
    {"calib/undistort_points/f64/d14/i5/70", [] { return undistortPoints<double>(false, 14, 5, 70); }},
    {"calib/fisheye_undistort_points/f64/70", [] { return undistortPoints<double>(true, 4, 0, 70); }},
    {"calib/fisheye_undistort_points/f32/37", [] { return undistortPoints<float>(true, 4, 0, 37); }},
    {"calib/stereo_rectify/horizontal/matrix", [] { return stereo(false); }},
    {"calib/stereo_rectify/vertical/matrix", [] { return stereo(true); }},
    {"calib/stereo_rectify/horizontal/matrix/a0.5/960x600", [] { return stereo(false, 0.5, {960, 600}); }},
    {"calib/optimal/d14/a1", [] { return optimal(14, 1.0); }},
};

}  // namespace

TEST_CASE("calib: the camera geometry and linear algebra of the callers equal the recorded OpenCV 4.11 hashes", "[imgproc][calib]") {
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/calib.tsv"), Catch::Matchers::IsEmpty());
}

#ifdef GOLDEN_GLIBC_MATH
TEST_CASE("calib: the kernels with sin, cos, acos, tan of glibc x86-64 equal the recorded OpenCV 4.11 hashes", "[imgproc][calib]") {
    CHECK_THAT(golden::failures(libmCases, DAI_IMGPROC_TEST_DATA_DIR "/calib_libm.tsv"), Catch::Matchers::IsEmpty());
}
#endif

TEST_CASE("calib: invalid arguments throw with the function name", "[imgproc][calib]") {
    std::vector<double> x(3);
    REQUIRE_THROWS_WITH(ip::solveSvd(std::vector<double>(6, 1.0), std::vector<double>(2, 1.0), x), Catch::Matchers::ContainsSubstring("solveSvd"));
    REQUIRE_THROWS_WITH(ip::initUndistortRectifyMap({camera1, distortion(3), std::nullopt, newCamera}, {}),
                        Catch::Matchers::ContainsSubstring("initUndistortRectifyMap"));
    REQUIRE_THROWS_WITH(ip::initUndistortRectifyMap({camera1, {}, std::nullopt, {}}, {}), Catch::Matchers::ContainsSubstring("initUndistortRectifyMap"));
}
