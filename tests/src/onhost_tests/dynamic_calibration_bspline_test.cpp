#include <DynamicCalibration.hpp>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <depthai/depthai.hpp>
#include <variant>
#include <vector>

#include "../../../src/pipeline/node/DynamicCalibrationUtils.hpp"

namespace {
std::vector<float> rawDistortion() {
    std::vector<float> distortion(14, 0.0f);
    distortion[0] = -0.1f;
    return distortion;
}

dai::CalibrationHandler calibrationWithLens() {
    dai::CalibrationHandler calib;
    calib.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, rawDistortion());
    dai::BsplineCameraCalibration lens;
    lens.width = 1280;
    lens.height = 800;
    lens.nx = 20;
    lens.ny = 12;
    lens.gridBounds = {-0.9, -0.6, 0.9, 0.6};
    for(int i = 0; i < 2 * lens.nx * lens.ny; ++i) lens.controlPoints.push_back(0.02 * std::sin(1.7 * i + 0.3));
    calib.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, lens);
    return calib;
}

dcl::distortion_t dclDistortion(const dai::CalibrationHandler& calib, const std::vector<float>& frameDistortion) {
    const std::vector<std::vector<float>> halfK = {{400, 0, 320}, {0, 400, 200}, {0, 0, 1}};
    const auto handle = dai::node::DclUtils::convertDaiCalibrationToDcl(
        calib, dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_B, halfK, frameDistortion, dai::CameraModel::Perspective);
    dcl::distortion_t distortion;
    handle->getDistortion(distortion);
    return distortion;
}
}  // namespace

TEST_CASE("DynamicCalibration gets the OpenCV model and B-spline correction of a raw frame") {
    const auto calib = calibrationWithLens();
    const auto distortion = dclDistortion(calib, rawDistortion());
    REQUIRE(std::holds_alternative<dcl::BsplineDistortion>(distortion));
    const auto& lens = std::get<dcl::BsplineDistortion>(distortion);
    const auto stored = *calib.getBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B);
    CHECK(lens.distortionCoefficients[0] == Catch::Approx(-0.1));
    CHECK(lens.nx == stored.nx);
    CHECK(lens.ny == stored.ny);
    CHECK(lens.gridBounds[2] == Catch::Approx(stored.gridBounds[2]));
    CHECK(lens.controlPoints == stored.controlPoints);
    CHECK_NOTHROW(lens.validate());
}

TEST_CASE("DynamicCalibration uses the lens model when the camera has no OpenCV distortion") {
    auto calib = calibrationWithLens();
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, std::vector<float>(14, 0.0f));
    CHECK(std::holds_alternative<dcl::BsplineDistortion>(dclDistortion(calib, std::vector<float>(14, 0.0f))));
}

TEST_CASE("DynamicCalibration keeps the OpenCV model for undistorted frames and cameras without a lens model") {
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(dclDistortion(calibrationWithLens(), std::vector<float>(14, 0.0f))));
    auto calib = calibrationWithLens();
    calib.clearBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B);
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(dclDistortion(calib, rawDistortion())));
}
