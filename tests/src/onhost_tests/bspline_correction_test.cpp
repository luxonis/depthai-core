// B-spline correction on top of the OpenCV model: what it does to pixels, and that one correction serves every scaled
// or cropped image of the camera.
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <random>

#include "depthai/device/CalibrationHandler.hpp"
#include "utility/BsplineUtils.hpp"

using namespace dai::utility;

namespace {
constexpr std::array<double, 4> NATIVE_K = {{800., 805., 640., 400.}};

dai::BsplineCorrection correctionOf(double (*field)(double u, double v, int axis)) {
    dai::BsplineCorrection c;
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

TEST_CASE("A B-spline correction reproduces a linear displacement field exactly inside its grid") {
    const auto c = correctionOf(linearField);
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {1280, 600}}) {
        CAPTURE(p[0], p[1]);
        const auto u = normalized(NATIVE_K, p);
        const auto raw = correctBspline(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * linearField(u[0], u[1], 0)).margin(1e-9));
        CHECK(raw[1] == Catch::Approx(p[1] + NATIVE_K[1] * linearField(u[0], u[1], 1)).margin(1e-9));
    }
}

TEST_CASE("Outside its grid a B-spline correction keeps the value at the nearest grid point") {
    const auto c = correctionOf(linearField);
    // gridBounds x 0.8 -> 1280 px, y 0.5 -> 802.5 px; a point 100 px and 10000 px past the corner gets the corner value
    for(const double past : {100.0, 10000.0}) {
        CAPTURE(past);
        const std::array<double, 2> p = {{1280 + past, 802.5 + past}};
        const auto raw = correctBspline(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * linearField(0.8, 0.5, 0)).margin(1e-9));
        CHECK(raw[1] == Catch::Approx(p[1] + NATIVE_K[1] * linearField(0.8, 0.5, 1)).margin(1e-9));
    }
    const auto low = correctBspline(c, NATIVE_K, {{-5000, -5000}});
    CHECK(low[0] == Catch::Approx(-5000 + NATIVE_K[0] * linearField(-0.8, -0.5, 0)).margin(1e-9));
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

TEST_CASE("Batched correction takes the intrinsic matrix and validates the correction") {
    auto c = correctionOf(smoothField);
    const std::array<std::array<float, 3>, 3> matrix = {{{800, 0, 640}, {0, 805, 400}, {0, 0, 1}}};
    const auto raw = correctPointsBspline({{{640, 400}}, {{100, 50}}}, matrix, c);
    REQUIRE(raw.size() == 2);
    CHECK(raw[1][0] == Catch::Approx(correctBspline(c, NATIVE_K, {{100, 50}})[0]));
    c.controlPoints.pop_back();
    CHECK_THROWS_AS(correctPointsBspline({{{640, 400}}}, matrix, c), std::invalid_argument);
    c = correctionOf(smoothField);
    c.gridBounds[2] = c.gridBounds[0];
    CHECK_THROWS_AS(validateBspline(c), std::invalid_argument);
    c = correctionOf(smoothField);
    c.gridBounds = {-1e308, -0.5, 1e308, 0.5};  // Finite bounds whose span overflows
    CHECK_THROWS_AS(validateBspline(c), std::invalid_argument);
    c = correctionOf(smoothField);
    c.nx = 3;
    c.controlPoints.resize(2 * c.nx * c.ny);
    CHECK_THROWS_AS(validateBspline(c), std::invalid_argument);
}

TEST_CASE("Loading a calibration with validation rejects an invalid B-spline correction") {
    dai::CalibrationHandler handler;
    handler.setBsplineCorrection(dai::CameraBoardSocket::CAM_B, correctionOf(smoothField));
    auto json = handler.eepromToJson();
    CHECK_NOTHROW(dai::CalibrationHandler::fromJson(json, true));
    json["bsplineCorrections"][0][1]["controlPoints"].erase(0);
    CHECK_THROWS_WITH(dai::CalibrationHandler::fromJson(json, true), Catch::Matchers::ContainsSubstring("Invalid B-spline correction of CAM_B"));
}

TEST_CASE("requireBsplineCorrection returns a valid correction and names the camera of a missing or invalid one") {
    using Catch::Matchers::ContainsSubstring;
    using dai::CameraBoardSocket;
    dai::EepromData eeprom;
    eeprom.bsplineCorrections[CameraBoardSocket::CAM_B] = correctionOf(smoothField);
    CHECK(requireBsplineCorrection(eeprom, CameraBoardSocket::CAM_B).controlPoints == eeprom.bsplineCorrections[CameraBoardSocket::CAM_B].controlPoints);
    CHECK_THROWS_WITH(requireBsplineCorrection(eeprom, CameraBoardSocket::CAM_C), ContainsSubstring("camera CAM_C has no B-spline correction"));
    eeprom.bsplineCorrections[CameraBoardSocket::CAM_B].controlPoints.pop_back();
    CHECK_THROWS_WITH(requireBsplineCorrection(eeprom, CameraBoardSocket::CAM_B), ContainsSubstring("Invalid B-spline correction of camera CAM_B"));
}

namespace {
double cubicKernel(double t) {
    t = std::abs(t);
    if(t < 1) return (4 - 6 * t * t + 3 * t * t * t) / 6;
    if(t < 2) return (2 - t) * (2 - t) * (2 - t) / 6;
    return 0;
}

/** Sums every control point times its kernel weight: independent of the span selection of correctBspline */
std::array<double, 2> referenceCorrection(const dai::BsplineCorrection& c, const std::array<double, 4>& k, const std::array<double, 2>& p) {
    const double ux = (p[0] - k[2]) / k[0], uy = (p[1] - k[3]) / k[1];
    const double ix = 1 + (std::clamp(ux, c.gridBounds[0], c.gridBounds[2]) - c.gridBounds[0]) * (c.nx - 3) / (c.gridBounds[2] - c.gridBounds[0]);
    const double iy = 1 + (std::clamp(uy, c.gridBounds[1], c.gridBounds[3]) - c.gridBounds[1]) * (c.ny - 3) / (c.gridBounds[3] - c.gridBounds[1]);
    std::array<double, 2> d{{0, 0}};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            const double w = cubicKernel(ix - i) * cubicKernel(iy - j);
            d[0] += w * c.controlPoints[2 * (j * c.nx + i)];
            d[1] += w * c.controlPoints[2 * (j * c.nx + i) + 1];
        }
    }
    return {{k[0] * (ux + d[0]) + k[2], k[1] * (uy + d[1]) + k[3]}};
}
}  // namespace

TEST_CASE("Random B-spline corrections match a reference sum over all control points, on and outside the grid") {
    const auto seed = std::random_device{}();
    CAPTURE(seed);
    std::mt19937 rng(seed);
    const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    for(int trial = 0; trial < 300; ++trial) {
        dai::BsplineCorrection c;
        c.nx = std::uniform_int_distribution<int>(4, 40)(rng);
        c.ny = std::uniform_int_distribution<int>(4, 40)(rng);
        const double x0 = uniform(-2, 0), y0 = uniform(-2, 0);
        c.gridBounds = {x0, y0, x0 + uniform(0.01, 3), y0 + uniform(0.01, 3)};
        for(int i = 0; i < 2 * c.nx * c.ny; ++i) c.controlPoints.push_back(uniform(-0.05, 0.05));
        validateBspline(c);
        const std::array<double, 4> k{{uniform(100, 3000), uniform(100, 3000), uniform(-500, 2500), uniform(-500, 2500)}};
        const auto pixelAt = [&](double u, double v) { return std::array<double, 2>{{k[0] * u + k[2], k[1] * v + k[3]}}; };
        std::vector<std::array<double, 2>> pixels;
        for(int i = 0; i < 20; ++i) pixels.push_back(pixelAt(uniform(x0 - 1, c.gridBounds[2] + 1), uniform(y0 - 1, c.gridBounds[3] + 1)));
        for(const double u : {c.gridBounds[0], c.gridBounds[2]}) {  // Grid edges, where the last span ends at t = 1
            for(const double v : {c.gridBounds[1], c.gridBounds[3]}) pixels.push_back(pixelAt(u, v));
        }
        for(const auto& p : pixels) {
            CAPTURE(trial, c.nx, c.ny, p[0], p[1]);
            const auto expected = referenceCorrection(c, k, p);
            const auto actual = correctBspline(c, k, p);
            CHECK(actual[0] == Catch::Approx(expected[0]).margin(1e-9));
            CHECK(actual[1] == Catch::Approx(expected[1]).margin(1e-9));
        }
    }
}

TEST_CASE("A constant B-spline correction is the same shift everywhere, and a NaN pixel is rejected") {
    dai::BsplineCorrection c;
    c.nx = 5;
    c.ny = 4;
    c.gridBounds = {-0.5, -0.5, 0.5, 0.5};
    for(int i = 0; i < c.nx * c.ny; ++i) {
        c.controlPoints.push_back(0.01);
        c.controlPoints.push_back(-0.02);
    }
    for(const std::array<double, 2> p : {std::array<double, 2>{0, 0}, {640, 400}, {1e9, -1e9}, {240, 0}}) {
        const auto raw = correctBspline(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * 0.01).margin(1e-6));
        CHECK(raw[1] == Catch::Approx(p[1] - NATIVE_K[1] * 0.02).margin(1e-6));
    }
    CHECK_THROWS_AS(correctBspline(c, NATIVE_K, {{std::nan(""), 0}}), std::invalid_argument);
}
