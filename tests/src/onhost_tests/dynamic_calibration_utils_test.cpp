#include <algorithm>
#include <catch2/catch_all.hpp>
#include <depthai/depthai.hpp>
#include <variant>
#include <vector>

// After the depthai headers: the DCL headers define macros that collide with depthai enumerators.
#include <DynamicCalibration.hpp>

#include "../../../src/pipeline/node/DynamicCalibrationUtils.hpp"

namespace {

// The coefficients sit at the start of a 14-value buffer of 9s, so a read past them returns 9, not 0.
dcl::distortion_t distortionOf(const std::vector<float>& given, dai::CameraModel model) {
    std::vector<float> coefficients(14, 9.0F);
    std::copy(given.begin(), given.end(), coefficients.begin());
    coefficients.resize(given.size());
    const std::array<std::array<float, 3>, 3> K{{{800.0F, 0.0F, 640.0F}, {0.0F, 800.0F, 400.0F}, {0.0F, 0.0F, 1.0F}}};
    const std::vector<std::vector<float>> R{{1.0F, 0.0F, 0.0F}, {0.0F, 1.0F, 0.0F}, {0.0F, 0.0F, 1.0F}};
    const auto handle = dai::node::DclUtils::createDclCalibration(K, coefficients, R, {0.0F, 0.0F, 0.0F}, model);
    dcl::distortion_t distortion;
    handle->getDistortion(distortion);
    return distortion;
}

}  // namespace

TEST_CASE("createDclCalibration zero-fills missing perspective coefficients", "[DynamicCalibration]") {
    auto distortion = std::get<dcl::PerspectiveDistortion>(distortionOf({0.1F, -0.2F, 0.001F, 0.002F, 0.03F}, dai::CameraModel::Perspective));
    dcl::scalar_t values[14];
    distortion.toArray(values);
    const std::vector<double> expected{0.1, -0.2, 0.001, 0.002, 0.03};
    for(std::size_t i = 0; i < 14; ++i) {
        CHECK(values[i] == Catch::Approx(i < expected.size() ? expected[i] : 0.0).margin(1e-7));
    }
}

TEST_CASE("createDclCalibration zero-fills missing fisheye coefficients", "[DynamicCalibration]") {
    auto distortion = std::get<dcl::FisheyeDistortion>(distortionOf({0.05F, -0.01F}, dai::CameraModel::Fisheye));
    dcl::scalar_t values[4];
    distortion.toArray(values);
    CHECK(values[0] == Catch::Approx(0.05).margin(1e-7));
    CHECK(values[1] == Catch::Approx(-0.01).margin(1e-7));
    CHECK(values[2] == 0.0);
    CHECK(values[3] == 0.0);
}
