#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <depthai/depthai.hpp>
#include <optional>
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

dai::CalibrationHandler calibrationWithRefinement() {
    dai::CalibrationHandler calib;
    calib.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, 1280, 800);
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, rawDistortion());
    dai::DistortionRefinement refinement;
    refinement.nx = 20;
    refinement.ny = 12;
    refinement.gridBounds = {-0.9, -0.6, 0.9, 0.6};
    for(int i = 0; i < 2 * refinement.nx * refinement.ny; ++i) refinement.coefficients.push_back(0.02 * std::sin(1.7 * i + 0.3));
    calib.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);
    return calib;
}

dcl::distortion_t dclDistortion(const dai::CalibrationHandler& calib,
                                bool distortionRefinement,
                                dai::CameraModel model = dai::CameraModel::Perspective,
                                std::optional<std::vector<float>> imageDistortion = std::nullopt) {
    const std::vector<std::vector<float>> halfK = {{400, 0, 320}, {0, 400, 200}, {0, 0, 1}};
    const auto handle =
        dai::node::DclUtils::convertDaiCalibrationToDcl(calib,
                                                        dai::CameraBoardSocket::CAM_B,
                                                        dai::CameraBoardSocket::CAM_B,
                                                        halfK,
                                                        imageDistortion.value_or(calib.getDistortionCoefficients(dai::CameraBoardSocket::CAM_B)),
                                                        model,
                                                        distortionRefinement);
    dcl::distortion_t distortion;
    handle->getDistortion(distortion);
    return distortion;
}
}  // namespace

TEST_CASE("With the pipeline's distortion refinement on, DynamicCalibration gets the OpenCV model and the refinement") {
    const auto calib = calibrationWithRefinement();
    const auto distortion = dclDistortion(calib, true);
    REQUIRE(std::holds_alternative<dcl::RefinedPerspectiveDistortion>(distortion));
    const auto& refinement = std::get<dcl::RefinedPerspectiveDistortion>(distortion);
    const auto stored = *calib.getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    CHECK(refinement.distortionCoefficients[0] == Catch::Approx(-0.1));
    CHECK(refinement.nx == stored.nx);
    CHECK(refinement.ny == stored.ny);
    CHECK(refinement.gridBounds[2] == Catch::Approx(stored.gridBounds[2]));
    CHECK(refinement.coefficients == stored.coefficients);
    CHECK_NOTHROW(refinement.validate());
}

TEST_CASE("DynamicCalibration uses the distortion refinement when the camera has no OpenCV distortion") {
    auto calib = calibrationWithRefinement();
    const auto refinement = *calib.getDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    calib.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, std::vector<float>(14, 0.0f));  // Clears the refinement
    calib.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinement);
    CHECK(std::holds_alternative<dcl::RefinedPerspectiveDistortion>(dclDistortion(calib, true)));
}

TEST_CASE("With the distortion refinement off, DynamicCalibration keeps the OpenCV model; on, so does a camera without one") {
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(dclDistortion(calibrationWithRefinement(), false)));
    auto calib = calibrationWithRefinement();
    calib.clearDistortionRefinement(dai::CameraBoardSocket::CAM_B);
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(dclDistortion(calib, true)));
    CHECK(std::holds_alternative<dcl::FisheyeDistortion>(dclDistortion(calib, true, dai::CameraModel::Fisheye)));
}

TEST_CASE("DynamicCalibration refuses a distortion refinement on a fisheye camera instead of dropping it") {
    CHECK_THROWS_WITH(dclDistortion(calibrationWithRefinement(), true, dai::CameraModel::Fisheye),
                      Catch::Matchers::ContainsSubstring("only to perspective cameras"));
    CHECK(std::holds_alternative<dcl::FisheyeDistortion>(dclDistortion(calibrationWithRefinement(), false, dai::CameraModel::Fisheye)));
}

TEST_CASE("DynamicCalibration does not refine an already undistorted image again") {
    const auto distortion = dclDistortion(calibrationWithRefinement(), true, dai::CameraModel::Perspective, std::vector<float>{});
    CHECK(std::holds_alternative<dcl::PerspectiveDistortion>(distortion));
}
