// dai::utility B-spline lens model functions against reference pixels of the same lens. The control points
// come from a formula so the test can rebuild them; rays include points far outside the grid (extrapolation).
#include <catch2/catch_all.hpp>
#include <cmath>

#include "depthai/device/CalibrationHandler.hpp"
#include "utility/BsplineUtils.hpp"

using namespace dai::utility;

namespace {
dai::BsplineCameraCalibration testLens() {
    dai::BsplineCameraCalibration lens;
    lens.width = 1280;
    lens.height = 800;
    lens.nx = 20;
    lens.ny = 12;
    lens.fovXDegrees = 106;
    lens.intrinsics = {800., 805., 640., 400.};
    for(int i = 0; i < 2 * lens.nx * lens.ny; ++i) lens.controlPoints.push_back(0.02 * std::sin(1.7 * i + 0.3));
    validateBspline(lens);
    return lens;
}
}  // namespace

TEST_CASE("B-spline lens model matches the reference projection and inverts it") {
    const auto lens = testLens();

    const std::vector<std::pair<std::array<double, 3>, std::array<double, 2>>> golden = {
        {{0.0, 0.0, 1.0}, {638.6443487017414, 399.8500920736482}},
        {{0.3, -0.2, 1.0}, {869.2423530397881, 247.2188528465151}},
        {{-0.7, 0.45, 1.0}, {151.89535377328053, 712.7533453503304}},
        {{1.4, 0.9, 1.0}, {1401.1615253960204, 894.4574787020676}},
        {{-2.5, -1.6, 1.0}, {24.097546795522817, -737.5988433571092}},
        {{0.05, 1.2, 1.0}, {713.9428224385545, 1179.687254396894}},
        {{3.0, 2.0, 1.0}, {1368.2098517067698, 3263.33458940758}},
        {{-0.9, -0.6, 0.4}, {-110.41869264592958, -462.711155560644}},
    };
    for(const auto& [ray, pixel] : golden) {
        CAPTURE(ray[0], ray[1], ray[2]);
        const auto projected = projectBspline(lens, ray);
        CHECK(projected[0] == Catch::Approx(pixel[0]).margin(1e-8));
        CHECK(projected[1] == Catch::Approx(pixel[1]).margin(1e-8));
    }
    // Inside the image, unproject returns the ray that projects back to the pixel
    for(const auto& [ray, pixel] : golden) {
        if(pixel[0] < 0 || pixel[0] >= lens.width || pixel[1] < 0 || pixel[1] >= lens.height) continue;
        const auto back = projectBspline(lens, unprojectBspline(lens, pixel));
        CHECK(back[0] == Catch::Approx(pixel[0]).margin(1e-5));
        CHECK(back[1] == Catch::Approx(pixel[1]).margin(1e-5));
    }
}

TEST_CASE("A scaled and cropped B-spline lens projects to the scaled and cropped native pixel") {
    const auto lens = testLens();
    // 1280x800 downscaled by 2, then cropped at (40, 20)
    const auto scaled = scaleBspline(lens, 560, 360, {0.5, 0.5}, {-40, -20});
    validateBspline(scaled);
    for(const std::array<double, 3> ray : {std::array<double, 3>{0.0, 0.0, 1.0}, {0.3, -0.2, 1.0}, {-0.7, 0.45, 1.0}, {1.4, 0.9, 1.0}}) {
        const auto native = projectBspline(lens, ray);
        const auto projected = projectBspline(scaled, ray);
        CHECK(projected[0] == Catch::Approx(native[0] * 0.5 - 40).margin(1e-9));
        CHECK(projected[1] == Catch::Approx(native[1] * 0.5 - 20).margin(1e-9));
    }
}

TEST_CASE("CalibrationHandler resizes and crops the B-spline lens like the intrinsic matrix") {
    const auto lens = testLens();
    dai::CalibrationHandler calib;
    calib.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, {{800, 0, 640}, {0, 805, 400}, {0, 0, 1}}, 1280, 800);
    calib.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, lens);
    // Resized to 640x400, then cropped to (40, 20)-(600, 380)
    const auto scaled = calib.getBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, 640, 400, {40, 20}, {600, 380}, false);
    REQUIRE(scaled);
    CHECK(scaled->width == 560);
    CHECK(scaled->height == 360);
    for(const std::array<double, 3> ray : {std::array<double, 3>{0.0, 0.0, 1.0}, {0.3, -0.2, 1.0}, {-0.7, 0.45, 1.0}}) {
        const auto native = projectBspline(lens, ray);
        const auto projected = projectBspline(*scaled, ray);
        CHECK(projected[0] == Catch::Approx(native[0] * 0.5 - 40).margin(1e-4));
        CHECK(projected[1] == Catch::Approx(native[1] * 0.5 - 20).margin(1e-4));
    }
    CHECK_FALSE(calib.getBsplineCameraCalibration(dai::CameraBoardSocket::CAM_C, 640, 400));

    // Default keepAspectRatio: 16:10 to 4:3 crops the sides, like the intrinsic matrix
    const auto cropped = calib.getBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, 640, 480);
    REQUIRE(cropped);
    CHECK(cropped->width == 640);
    CHECK(cropped->height == 480);
    const auto k = calib.getCameraIntrinsics(dai::CameraBoardSocket::CAM_B, 640, 480);
    CHECK(cropped->intrinsics[0] == Catch::Approx(lens.intrinsics[0] * k[0][0] / 800).epsilon(1e-6));
    CHECK(cropped->intrinsics[2] == Catch::Approx(k[0][2]).margin(1e-4));
    CHECK(cropped->intrinsics[3] == Catch::Approx(k[1][2]).margin(1e-4));
}

TEST_CASE("Batched project and unproject take the lens model parameters") {
    const auto lens = testLens();
    const std::vector<std::array<double, 3>> points{{0.0, 0.0, 1.0}, {0.3, -0.2, 1.0}, {-0.7, 0.45, 1.0}};
    const auto pixels = projectPointsBspline(points, lens.intrinsics, lens.controlPoints, lens.nx, lens.ny, lens.fovXDegrees);
    REQUIRE(pixels.size() == points.size());
    CHECK(pixels[1][0] == Catch::Approx(869.2423530397881).margin(1e-8));
    CHECK(pixels[1][1] == Catch::Approx(247.2188528465151).margin(1e-8));
    const auto rays = unprojectPointsBspline(pixels, lens.intrinsics, lens.controlPoints, lens.nx, lens.ny, lens.fovXDegrees);
    for(size_t i = 0; i < points.size(); ++i) {
        const double norm = std::hypot(std::hypot(points[i][0], points[i][1]), points[i][2]);
        for(int axis = 0; axis < 3; ++axis) CHECK(rays[i][axis] == Catch::Approx(points[i][axis] / norm).margin(1e-6));
    }
    CHECK_THROWS_AS(projectPointsBspline(points, lens.intrinsics, {1.0}, lens.nx, lens.ny, lens.fovXDegrees), std::invalid_argument);
}
