#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <depthai/depthai.hpp>
#include <variant>
#include <vector>

// After the depthai headers: the DCL headers define macros that collide with depthai enumerators.
#include <DynamicCalibration.hpp>

#include "../../../src/pipeline/node/DynamicCalibrationUtils.hpp"

namespace {
std::vector<float> rawDistortion() {
    std::vector<float> distortion(14, 0.0f);
    distortion[0] = -0.1f;
    return distortion;
}

dai::CalibrationHandler calibrationWithCorrection() {
    dai::CalibrationHandler calib;
    calib.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, rawDistortion());
    dai::BsplineCorrection correction;
    correction.nx = 20;
    correction.ny = 12;
    correction.gridBounds = {-0.9, -0.6, 0.9, 0.6};
    for(int i = 0; i < 2 * correction.nx * correction.ny; ++i) correction.controlPoints.push_back(0.02 * std::sin(1.7 * i + 0.3));
    calib.setBsplineCorrection(dai::CameraBoardSocket::CAM_B, correction);
    return calib;
}

dcl::distortion_t dclDistortion(const dai::CalibrationHandler& calib, bool bsplineCorrection, dai::CameraModel model = dai::CameraModel::Perspective) {
    const std::vector<std::vector<float>> halfK = {{400, 0, 320}, {0, 400, 200}, {0, 0, 1}};
    const auto handle = dai::node::DclUtils::convertDaiCalibrationToDcl(calib,
                                                                        dai::CameraBoardSocket::CAM_B,
                                                                        dai::CameraBoardSocket::CAM_B,
                                                                        halfK,
                                                                        calib.getDistortionCoefficients(dai::CameraBoardSocket::CAM_B),
                                                                        model,
                                                                        bsplineCorrection);
    dcl::distortion_t distortion;
    handle->getDistortion(distortion);
    return distortion;
}
}  // namespace

TEST_CASE("With the pipeline's B-spline correction on, DynamicCalibration gets the OpenCV model and the correction") {
    const auto calib = calibrationWithCorrection();
    const auto distortion = dclDistortion(calib, true);
    REQUIRE(std::holds_alternative<dcl::BsplineDistortion>(distortion));
    const auto& correction = std::get<dcl::BsplineDistortion>(distortion);
    const auto stored = *calib.getBsplineCorrection(dai::CameraBoardSocket::CAM_B);
    CHECK(correction.distortionCoefficients[0] == Catch::Approx(-0.1));
    CHECK(correction.nx == stored.nx);
    CHECK(correction.ny == stored.ny);
    CHECK(correction.gridBounds[2] == Catch::Approx(stored.gridBounds[2]));
    CHECK(correction.controlPoints == stored.controlPoints);
    CHECK_NOTHROW(correction.validate());
}

TEST_CASE("DynamicCalibration uses the B-spline correction when the camera has no OpenCV distortion") {
    auto calib = calibrationWithCorrection();
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, std::vector<float>(14, 0.0f));
    CHECK(std::holds_alternative<dcl::BsplineDistortion>(dclDistortion(calib, true)));
}

TEST_CASE("With the B-spline correction off, DynamicCalibration keeps the OpenCV model; on, a camera without one is refused") {
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(dclDistortion(calibrationWithCorrection(), false)));
    auto calib = calibrationWithCorrection();
    calib.clearBsplineCorrection(dai::CameraBoardSocket::CAM_B);
    CHECK_THROWS_WITH(dclDistortion(calib, true), Catch::Matchers::ContainsSubstring("camera CAM_B has no B-spline correction"));
}

TEST_CASE("DynamicCalibration refuses a B-spline correction on a fisheye camera instead of dropping it") {
    CHECK_THROWS_WITH(dclDistortion(calibrationWithCorrection(), true, dai::CameraModel::Fisheye),
                      Catch::Matchers::ContainsSubstring("only to perspective cameras"));
    CHECK(std::holds_alternative<dcl::FisheyeDistortion>(dclDistortion(calibrationWithCorrection(), false, dai::CameraModel::Fisheye)));
}
