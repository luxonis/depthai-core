// B-spline correction on top of the OpenCV model: what it does to pixels, and that one correction serves every scaled
// or cropped image of the camera.
#include <catch2/catch_all.hpp>
#include <cmath>

#include "depthai/device/CalibrationHandler.hpp"
#include "utility/BsplineUtils.hpp"

using namespace dai::utility;

namespace {
constexpr std::array<double, 4> NATIVE_K = {{800., 805., 640., 400.}};

dai::BsplineCameraCalibration correctionOf(double (*field)(double u, double v, int axis)) {
    dai::BsplineCameraCalibration c;
    c.width = 1280;
    c.height = 800;
    c.nx = 12;
    c.ny = 8;
    c.gridBounds = {-0.8, -0.5, 0.8, 0.5};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            // Knot i spans gridBounds from i = 1 to nx - 2
            const double u = c.gridBounds[0] + (i - 1) * (c.gridBounds[2] - c.gridBounds[0]) / (c.nx - 3);
            const double v = c.gridBounds[1] + (j - 1) * (c.gridBounds[3] - c.gridBounds[1]) / (c.ny - 3);
            c.controlPoints.push_back(field(u, v, 0));
            c.controlPoints.push_back(field(u, v, 1));
        }
    }
    validateBspline(c);
    return c;
}

double linearField(double u, double v, int axis) {
    return axis == 0 ? 0.01 + 0.02 * u - 0.03 * v : -0.005 + 0.01 * u + 0.04 * v;
}

double smoothField(double u, double v, int axis) {
    return axis == 0 ? 0.01 * std::sin(3 * u) * std::cos(2 * v) : 0.008 * std::cos(4 * u);
}

std::array<double, 2> normalized(const std::array<double, 4>& k, const std::array<double, 2>& p) {
    return {{(p[0] - k[2]) / k[0], (p[1] - k[3]) / k[1]}};
}
}  // namespace

TEST_CASE("A B-spline correction reproduces a linear displacement field exactly, inside and outside its grid") {
    const auto c = correctionOf(linearField);
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {-300, -200}, {1800, 1100}}) {
        CAPTURE(p[0], p[1]);
        const auto u = normalized(NATIVE_K, p);
        const auto raw = correctBspline(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * linearField(u[0], u[1], 0)).margin(1e-9));
        CHECK(raw[1] == Catch::Approx(p[1] + NATIVE_K[1] * linearField(u[0], u[1], 1)).margin(1e-9));
    }
}

TEST_CASE("A zero B-spline correction leaves the OpenCV pixel unchanged") {
    const auto c = correctionOf([](double, double, int) { return 0.0; });
    const auto raw = correctBspline(c, NATIVE_K, {{123.5, 456.25}});
    CHECK(raw[0] == 123.5);
    CHECK(raw[1] == 456.25);
}

TEST_CASE("One B-spline correction serves a scaled and cropped image through its intrinsics") {
    const auto c = correctionOf(smoothField);
    // 1280x800 downscaled by 2, then cropped at (40, 20)
    const std::array<double, 4> scaledK = {{NATIVE_K[0] / 2, NATIVE_K[1] / 2, NATIVE_K[2] / 2 - 40, NATIVE_K[3] / 2 - 20}};
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {300, 600}}) {
        const auto native = correctBspline(c, NATIVE_K, p);
        const auto scaled = correctBspline(c, scaledK, {{p[0] / 2 - 40, p[1] / 2 - 20}});
        CHECK(scaled[0] == Catch::Approx(native[0] / 2 - 40).margin(1e-9));
        CHECK(scaled[1] == Catch::Approx(native[1] / 2 - 20).margin(1e-9));
    }
}

TEST_CASE("Batched correction validates the correction") {
    auto c = correctionOf(smoothField);
    const auto raw = correctPointsBspline({{{640, 400}}, {{100, 50}}}, NATIVE_K, c);
    REQUIRE(raw.size() == 2);
    CHECK(raw[1][0] == Catch::Approx(correctBspline(c, NATIVE_K, {{100, 50}})[0]));
    c.controlPoints.pop_back();
    CHECK_THROWS_AS(correctPointsBspline({{{640, 400}}}, NATIVE_K, c), std::invalid_argument);
    c = correctionOf(smoothField);
    c.gridBounds[2] = c.gridBounds[0];
    CHECK_THROWS_AS(validateBspline(c), std::invalid_argument);
}
