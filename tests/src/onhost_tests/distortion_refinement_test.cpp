// Distortion refinement on top of the OpenCV model: what it does to pixels, and that one refinement serves every scaled
// or cropped image of the camera.
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <random>
#include <tuple>

#include "depthai/device/CalibrationHandler.hpp"
#include "utility/DistortionRefinementUtils.hpp"

using namespace dai::utility;

namespace {
constexpr std::array<double, 4> NATIVE_K = {{800., 805., 640., 400.}};

// Calibration wire format before distortion refinements were introduced.
struct LegacyEepromData : dai::EepromData {};
NOP_EXTERNAL_STRUCTURE(LegacyEepromData,
                       version,
                       boardCustom,
                       boardName,
                       boardRev,
                       boardConf,
                       hardwareConf,
                       productName,
                       deviceName,
                       batchName,
                       batchTime,
                       boardOptions,
                       cameraData,
                       stereoRectificationData,
                       imuExtrinsics,
                       housingExtrinsics,
                       miscellaneousData,
                       stereoUseSpecTranslation,
                       stereoEnableDistortionCorrection,
                       verticalCameraSocket,
                       imuCalibrationParams);

struct LegacyCalibrationHandler {
    LegacyEepromData eepromData;
    NOP_STRUCTURE(LegacyCalibrationHandler, eepromData);
};

/** DistortionRefinementEvaluator with the pinhole intrinsic matrix of k = {fx, fy, cx, cy} */
std::array<double, 2> correct(const dai::DistortionRefinement& c, const std::array<double, 4>& k, const std::array<double, 2>& p) {
    const std::array<std::array<float, 3>, 3> matrix{{{float(k[0]), 0, float(k[2])}, {0, float(k[1]), float(k[3])}, {0, 0, 1}}};
    return DistortionRefinementEvaluator(c, matrix).refine(p);
}

dai::DistortionRefinement refinementOf(double (*field)(double u, double v, int axis)) {
    dai::DistortionRefinement c;
    c.nx = 12;
    c.ny = 8;
    c.gridBounds = {-0.8, -0.5, 0.8, 0.5};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            // Knot i spans gridBounds from i = 1 to nx - 2
            const double u = c.gridBounds[0] + (i - 1) * (c.gridBounds[2] - c.gridBounds[0]) / (c.nx - 3);
            const double v = c.gridBounds[1] + (j - 1) * (c.gridBounds[3] - c.gridBounds[1]) / (c.ny - 3);
            c.coefficients.push_back(field(u, v, 0));
            c.coefficients.push_back(field(u, v, 1));
        }
    }
    validateDistortionRefinement(c);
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

TEST_CASE("Libnop keeps the legacy calibration format when there are no distortion refinements") {
    constexpr auto encoding = dai::SerializationType::LIBNOP;
    constexpr auto socket = dai::CameraBoardSocket::CAM_B;
    LegacyCalibrationHandler legacy;
    legacy.eepromData.boardName = "Legacy board";
    legacy.eepromData.cameraData[socket].distortionCoeff = {0.01f, -0.02f, 0.003f, -0.001f};
    const auto legacyBytes = serialize<encoding>(legacy);
    const dai::CalibrationHandler calibration(legacy.eepromData);
    CHECK(serialize<encoding>(calibration) == legacyBytes);

    auto restored = calibration;
    const auto refinement = refinementOf(smoothField);
    restored.setDistortionRefinement(socket, refinement);
    const auto refinedBytes = serialize<encoding>(restored);
    REQUIRE(deserialize<encoding>(refinedBytes, restored));
    const auto decodedRefinement = restored.getDistortionRefinement(socket);
    REQUIRE(decodedRefinement.has_value());
    CHECK(nlohmann::json(*decodedRefinement) == nlohmann::json(refinement));
    CHECK(restored.getEepromData().cameraData.at(socket).distortionCoeff == legacy.eepromData.cameraData.at(socket).distortionCoeff);

    REQUIRE(deserialize<encoding>(legacyBytes, restored));
    CHECK_FALSE(restored.getDistortionRefinement(socket).has_value());
    CHECK(restored.eepromToJson() == calibration.eepromToJson());

    const auto legacyWithFlag = serialize<encoding>(std::make_tuple(legacy, true));
    std::tuple<dai::CalibrationHandler, bool> decodedWithFlag;
    REQUIRE(deserialize<encoding>(legacyWithFlag, decodedWithFlag));
    CHECK(std::get<1>(decodedWithFlag));
    CHECK(std::get<0>(decodedWithFlag).eepromToJson() == calibration.eepromToJson());
}

TEST_CASE("Zero padding imported distortion coefficients preserves the refinement") {
    constexpr auto socket = dai::CameraBoardSocket::CAM_B;
    const std::vector<float> coefficients = {0.01f, -0.02f, 0.003f, -0.001f};
    dai::EepromData imported;
    imported.cameraData[socket].distortionCoeff = coefficients;
    auto handler = dai::CalibrationHandler::fromJson(imported);
    handler.setDistortionRefinement(socket, refinementOf(smoothField));

    handler.setDistortionCoefficients(socket, coefficients);
    CHECK(handler.getDistortionRefinement(socket).has_value());

    auto changed = coefficients;
    changed.push_back(0.01f);
    handler.setDistortionCoefficients(socket, changed);
    CHECK_FALSE(handler.getDistortionRefinement(socket).has_value());
}

TEST_CASE("A distortion refinement reproduces a linear displacement field exactly inside its grid") {
    const auto c = refinementOf(linearField);
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {1280, 600}}) {
        CAPTURE(p[0], p[1]);
        const auto u = normalized(NATIVE_K, p);
        const auto raw = correct(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * linearField(u[0], u[1], 0)).margin(1e-9));
        CHECK(raw[1] == Catch::Approx(p[1] + NATIVE_K[1] * linearField(u[0], u[1], 1)).margin(1e-9));
    }
}

TEST_CASE("A distortion refinement evaluator retains the coefficients it validated") {
    constexpr auto socket = dai::CameraBoardSocket::CAM_B;
    const std::array<std::array<float, 3>, 3> matrix = {{{800, 0, 640}, {0, 805, 400}, {0, 0, 1}}};
    const std::array<double, 2> pixel = {640, 400};
    auto refinement = refinementOf(smoothField);
    const DistortionRefinementEvaluator evaluator(refinement, matrix);
    const auto expected = evaluator.refine(pixel);

    dai::CalibrationHandler calibration;
    calibration.setDistortionRefinement(socket, refinement);
    const DistortionRefinementEvaluator fromTemporary(calibration.getEepromData().distortionRefinements.at(socket), matrix);
    CHECK(fromTemporary.refine(pixel) == expected);

    std::fill(refinement.coefficients.begin(), refinement.coefficients.end(), 0.0);
    CHECK(evaluator.refine(pixel) == expected);
}

TEST_CASE("Outside its grid a distortion refinement keeps the value at the nearest grid point") {
    const auto c = refinementOf(linearField);
    // gridBounds x 0.8 -> 1280 px, y 0.5 -> 802.5 px; a point 100 px and 10000 px past the corner gets the corner value
    for(const double past : {100.0, 10000.0}) {
        CAPTURE(past);
        const std::array<double, 2> p = {{1280 + past, 802.5 + past}};
        const auto raw = correct(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * linearField(0.8, 0.5, 0)).margin(1e-9));
        CHECK(raw[1] == Catch::Approx(p[1] + NATIVE_K[1] * linearField(0.8, 0.5, 1)).margin(1e-9));
    }
    const auto low = correct(c, NATIVE_K, {{-5000, -5000}});
    CHECK(low[0] == Catch::Approx(-5000 + NATIVE_K[0] * linearField(-0.8, -0.5, 0)).margin(1e-9));
}

TEST_CASE("A zero distortion refinement leaves the OpenCV pixel unchanged") {
    const auto c = refinementOf([](double, double, int) { return 0.0; });
    const auto raw = correct(c, NATIVE_K, {{123.5, 456.25}});
    CHECK(raw[0] == 123.5);
    CHECK(raw[1] == 456.25);
    const auto huge = correct(c, NATIVE_K, {{1e307, 1e307}});  // Overflows in K^-1: passed through, not NaN
    CHECK(huge[0] == Catch::Approx(1e307));
    CHECK(huge[1] == Catch::Approx(1e307));
}

TEST_CASE("One distortion refinement serves a scaled and cropped image through its intrinsics") {
    const auto c = refinementOf(smoothField);
    // 1280x800 downscaled by 2, then cropped at (40, 20)
    const std::array<double, 4> scaledK = {{NATIVE_K[0] / 2, NATIVE_K[1] / 2, NATIVE_K[2] / 2 - 40, NATIVE_K[3] / 2 - 20}};
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {300, 600}}) {
        const auto native = correct(c, NATIVE_K, p);
        const auto scaled = correct(c, scaledK, {{p[0] / 2 - 40, p[1] / 2 - 20}});
        CHECK(scaled[0] == Catch::Approx(native[0] / 2 - 40).margin(1e-9));
        CHECK(scaled[1] == Catch::Approx(native[1] / 2 - 20).margin(1e-9));
    }
}

TEST_CASE("One distortion refinement serves a flipped image, whose focal lengths are negative") {
    const auto c = refinementOf(smoothField);
    const std::array<double, 4> flippedK = {{-NATIVE_K[0], -NATIVE_K[1], 1279 - NATIVE_K[2], 799 - NATIVE_K[3]}};
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {300, 600}}) {
        const auto native = correct(c, NATIVE_K, p);
        const auto flipped = correct(c, flippedK, {{1279 - p[0], 799 - p[1]}});
        CHECK(flipped[0] == Catch::Approx(1279 - native[0]).margin(1e-9));
        CHECK(flipped[1] == Catch::Approx(799 - native[1]).margin(1e-9));
    }
}

TEST_CASE("Batched refinement takes the intrinsic matrix and validates the refinement") {
    auto c = refinementOf(smoothField);
    const std::array<std::array<float, 3>, 3> matrix = {{{800, 0, 640}, {0, 805, 400}, {0, 0, 1}}};
    const auto raw = refinePixels(c, matrix, {{{640, 400}}, {{100, 50}}});
    REQUIRE(raw.size() == 2);
    CHECK(raw[1][0] == Catch::Approx(correct(c, NATIVE_K, {{100, 50}})[0]));
    c.coefficients.pop_back();
    CHECK_THROWS_AS(refinePixels(c, matrix, {{{640, 400}}}), std::invalid_argument);
    c = refinementOf(smoothField);
    c.gridBounds[2] = c.gridBounds[0];
    CHECK_THROWS_AS(validateDistortionRefinement(c), std::invalid_argument);
    c = refinementOf(smoothField);
    c.gridBounds = {-1e308, -0.5, 1e308, 0.5};  // Finite bounds whose span overflows
    CHECK_THROWS_AS(validateDistortionRefinement(c), std::invalid_argument);
    c = refinementOf(smoothField);
    c.nx = 3;
    c.coefficients.resize(2 * c.nx * c.ny);
    CHECK_THROWS_AS(validateDistortionRefinement(c), std::invalid_argument);
}

TEST_CASE("Loading a calibration with validation rejects an invalid distortion refinement") {
    dai::CalibrationHandler handler;
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, refinementOf(smoothField));
    auto json = handler.eepromToJson();
    CHECK_NOTHROW(dai::CalibrationHandler::fromJson(json, true));
    json["distortionRefinements"][0][1]["coefficients"].erase(0);
    CHECK_THROWS_WITH(dai::CalibrationHandler::fromJson(json, true), Catch::Matchers::ContainsSubstring("Invalid distortion refinement of CAM_B"));
}

TEST_CASE("Changing a camera's OpenCV model clears its stale distortion refinement") {
    dai::CalibrationHandler handler;
    const std::vector<std::vector<float>> k = {{800.f, 0.f, 640.f}, {0.f, 805.f, 400.f}, {0.f, 0.f, 1.f}};
    const std::vector<float> dist = {0.1f, -0.2f, 0.001f, -0.002f};
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, k, 1280, 800);
    handler.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, dist);
    handler.setCameraType(dai::CameraBoardSocket::CAM_B, dai::CameraModel::Perspective);
    const auto r = refinementOf(smoothField);
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, r);
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_C, r);

    // Calling the setters with identical values keeps the refinement
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, k, 1280, 800);
    handler.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, dist);
    handler.setCameraType(dai::CameraBoardSocket::CAM_B, dai::CameraModel::Perspective);
    CHECK(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());

    // Changing intrinsics clears only that camera's refinement
    auto kChanged = k;
    kChanged[0][0] = 810.f;
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, kChanged, 1280, 800);
    CHECK_FALSE(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());
    CHECK(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_C).has_value());

    // Changing resolution clears the refinement
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, r);
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, kChanged, 640, 400);
    CHECK_FALSE(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());

    // Changing distortion coefficients clears the refinement
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, r);
    handler.setDistortionCoefficients(dai::CameraBoardSocket::CAM_B, {0.2f, -0.2f, 0.001f, -0.002f});
    CHECK_FALSE(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());

    // Changing camera model clears the refinement
    handler.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, r);
    handler.setCameraType(dai::CameraBoardSocket::CAM_B, dai::CameraModel::Fisheye);
    CHECK_FALSE(handler.getDistortionRefinement(dai::CameraBoardSocket::CAM_B).has_value());
}

namespace {
double cubicKernel(double t) {
    t = std::abs(t);
    if(t < 1) return (4 - 6 * t * t + 3 * t * t * t) / 6;
    if(t < 2) return (2 - t) * (2 - t) * (2 - t) / 6;
    return 0;
}

/** Sums every coefficient times its kernel weight: independent of the span selection of DistortionRefinementEvaluator */
std::array<double, 2> referenceRefinement(const dai::DistortionRefinement& c, const std::array<double, 4>& k, const std::array<double, 2>& p) {
    const double ux = (p[0] - k[2]) / k[0], uy = (p[1] - k[3]) / k[1];
    const double ix = 1 + (std::clamp(ux, c.gridBounds[0], c.gridBounds[2]) - c.gridBounds[0]) * (c.nx - 3) / (c.gridBounds[2] - c.gridBounds[0]);
    const double iy = 1 + (std::clamp(uy, c.gridBounds[1], c.gridBounds[3]) - c.gridBounds[1]) * (c.ny - 3) / (c.gridBounds[3] - c.gridBounds[1]);
    std::array<double, 2> d{{0, 0}};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            const double w = cubicKernel(ix - i) * cubicKernel(iy - j);
            d[0] += w * c.coefficients[2 * (j * c.nx + i)];
            d[1] += w * c.coefficients[2 * (j * c.nx + i) + 1];
        }
    }
    return {{k[0] * (ux + d[0]) + k[2], k[1] * (uy + d[1]) + k[3]}};
}
}  // namespace

TEST_CASE("Random distortion refinements match a reference sum over all control points, on and outside the grid") {
    const auto seed = std::random_device{}();
    CAPTURE(seed);
    std::mt19937 rng(seed);
    const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    for(int trial = 0; trial < 300; ++trial) {
        dai::DistortionRefinement c;
        c.nx = std::uniform_int_distribution<int>(4, 40)(rng);
        c.ny = std::uniform_int_distribution<int>(4, 40)(rng);
        const double x0 = uniform(-2, 0), y0 = uniform(-2, 0);
        c.gridBounds = {x0, y0, x0 + uniform(0.01, 3), y0 + uniform(0.01, 3)};
        for(int i = 0; i < 2 * c.nx * c.ny; ++i) c.coefficients.push_back(uniform(-0.05, 0.05));
        validateDistortionRefinement(c);
        const std::array<double, 4> k{
            // Integers: exact in the float intrinsic matrix
            {std::round(uniform(100, 3000)), std::round(uniform(100, 3000)), std::round(uniform(-500, 2500)), std::round(uniform(-500, 2500))}};
        const auto pixelAt = [&](double u, double v) { return std::array<double, 2>{{k[0] * u + k[2], k[1] * v + k[3]}}; };
        std::vector<std::array<double, 2>> pixels;
        for(int i = 0; i < 20; ++i) pixels.push_back(pixelAt(uniform(x0 - 1, c.gridBounds[2] + 1), uniform(y0 - 1, c.gridBounds[3] + 1)));
        for(const double u : {c.gridBounds[0], c.gridBounds[2]}) {  // Grid edges, where the last span ends at t = 1
            for(const double v : {c.gridBounds[1], c.gridBounds[3]}) pixels.push_back(pixelAt(u, v));
        }
        for(const auto& p : pixels) {
            CAPTURE(trial, c.nx, c.ny, p[0], p[1]);
            const auto expected = referenceRefinement(c, k, p);
            const auto actual = correct(c, k, p);
            CHECK(actual[0] == Catch::Approx(expected[0]).margin(1e-9));
            CHECK(actual[1] == Catch::Approx(expected[1]).margin(1e-9));
        }
    }
}

TEST_CASE("A constant distortion refinement is the same shift everywhere") {
    dai::DistortionRefinement c;
    c.nx = 5;
    c.ny = 4;
    c.gridBounds = {-0.5, -0.5, 0.5, 0.5};
    for(int i = 0; i < c.nx * c.ny; ++i) {
        c.coefficients.push_back(0.01);
        c.coefficients.push_back(-0.02);
    }
    for(const std::array<double, 2> p : {std::array<double, 2>{0, 0}, {640, 400}, {1e9, -1e9}, {240, 0}}) {
        const auto raw = correct(c, NATIVE_K, p);
        CHECK(raw[0] == Catch::Approx(p[0] + NATIVE_K[0] * 0.01).margin(1e-6));
        CHECK(raw[1] == Catch::Approx(p[1] - NATIVE_K[1] * 0.02).margin(1e-6));
    }
}

TEST_CASE("The intrinsic matrix applies skew, and a nonfinite pixel or one on the vanishing line passes through") {
    const auto c = refinementOf([](double, double, int axis) { return axis == 0 ? 0.0 : 0.01; });
    const std::array<std::array<float, 3>, 3> skewed = {{{800, 100, 640}, {0, 800, 400}, {0, 0, 1}}};
    const auto raw = DistortionRefinementEvaluator(c, skewed).refine({{640, 400}});
    CHECK(raw[0] == Catch::Approx(641).margin(1e-9));
    CHECK(raw[1] == Catch::Approx(408).margin(1e-9));
    const auto invalid = refinePixels(c, skewed, {{{INFINITY, 400}}, {{std::nan(""), 400}}});
    CHECK(std::isinf(invalid[0][0]));
    CHECK(invalid[0][1] == 400);
    CHECK(std::isnan(invalid[1][0]));
    const std::array<std::array<float, 3>, 3> perspective = {{{1, 0, 0}, {0, 1, 0}, {1, 0, 1}}};  // K^-1 sends x = 1 to infinity
    const auto onVanishingLine = DistortionRefinementEvaluator(c, perspective).refine({{1, 0.25}});
    CHECK(onVanishingLine[0] == 1);
    CHECK(onVanishingLine[1] == 0.25);
}

TEST_CASE("One distortion refinement serves an image warped by a homography through its intrinsic matrix") {
    const auto c = refinementOf(smoothField);
    // Dyadic entries: H * K0 is exact in float, so any difference comes from DistortionRefinementEvaluator
    const std::array<std::array<double, 3>, 3> h = {{{0.75, 0.125, 32}, {-0.0625, 1.25, -16}, {1. / 4096, -1. / 8192, 1}}};
    const std::array<std::array<float, 3>, 3> native = {{{800, 0, 640}, {0, 805, 400}, {0, 0, 1}}};
    std::array<std::array<float, 3>, 3> warped{};
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            for(int k = 0; k < 3; ++k) warped[i][j] += static_cast<float>(h[i][k] * native[k][j]);
        }
    }
    const auto warp = [&h](const std::array<double, 2>& p) {
        const double w = h[2][0] * p[0] + h[2][1] * p[1] + h[2][2];
        return std::array<double, 2>{{(h[0][0] * p[0] + h[0][1] * p[1] + h[0][2]) / w, (h[1][0] * p[0] + h[1][1] * p[1] + h[1][2]) / w}};
    };
    const DistortionRefinementEvaluator nativeEval(c, native);
    const DistortionRefinementEvaluator warpedEval(c, warped);
    for(const std::array<double, 2> p : {std::array<double, 2>{640, 400}, {100, 50}, {1250, 790}, {300, 600}}) {
        CAPTURE(p[0], p[1]);
        const auto expected = warp(nativeEval.refine(p));
        const auto actual = warpedEval.refine(warp(p));
        CHECK(actual[0] == Catch::Approx(expected[0]).margin(1e-6));
        CHECK(actual[1] == Catch::Approx(expected[1]).margin(1e-6));
    }
    CHECK_THROWS_AS(DistortionRefinementEvaluator(c, std::array<std::array<float, 3>, 3>{}), std::invalid_argument);
}

TEST_CASE("A point on the bound of a valid grid with a huge span stays finite") {
    dai::DistortionRefinement c;
    c.nx = c.ny = 128;
    c.gridBounds = {0, 0, 1e307, 1e307};
    c.coefficients.assign(2 * 128 * 128, 0.0);
    validateDistortionRefinement(c);
    const auto raw = correct(c, {{1, 1, 0, 0}}, {{1e307, 1e307}});
    CHECK(raw[0] == 1e307);
    CHECK(raw[1] == 1e307);
}

TEST_CASE("A distortion refinement matches golden values from scipy.interpolate.BSpline") {
    dai::DistortionRefinement c;
    c.nx = 7;
    c.ny = 5;
    c.gridBounds = {-0.6, -0.4, 0.8, 0.5};
    for(int k = 0; k < 2 * c.nx * c.ny; ++k) c.coefficients.push_back(std::round(1e6 * 0.01 * std::sin(0.7 * k + 0.3)) / 1e6);
    // BSpline.design_matrix on the integer knots -2 .. n + 1, so control point i sits at ix = i
    const std::vector<std::pair<std::array<double, 2>, std::array<double, 2>>> golden = {
        {{{0, 0}}, {{-0.0023279942950725253, -0.0013754532150177976}}},
        {{{-0.6, -0.4}}, {{-0.0022578611111111111, -0.00092361111111111094}}},
        {{{0.8, 0.5}}, {{-0.0021687777777777773, -0.00075997222222222221}}},
        {{{0.123, -0.321}}, {{0.0022396939382838105, 0.0016440282507305553}}},
        {{{0.5, 0.45}}, {{-0.0021155148427651161, -0.0023853567495977428}}},
        {{{2, -3}}, {{-0.0025378611111111114, -0.002236277777777778}}},
    };
    for(const auto& [u, d] : golden) {
        CAPTURE(u[0], u[1]);
        const auto raw = correct(c, {{1, 1, 0, 0}}, u);
        CHECK(raw[0] - u[0] == Catch::Approx(d[0]).margin(1e-12));
        CHECK(raw[1] - u[1] == Catch::Approx(d[1]).margin(1e-12));
    }
}

TEST_CASE("A random distortion refinement is continuous across every knot, up to the largest grid") {
    const auto seed = std::random_device{}();
    CAPTURE(seed);
    std::mt19937 rng(seed);
    const auto uniform = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); };
    for(int trial = 0; trial < 50; ++trial) {
        dai::DistortionRefinement c;
        c.nx = std::uniform_int_distribution<int>(4, 128)(rng);
        c.ny = std::uniform_int_distribution<int>(4, 128)(rng);
        c.gridBounds = {-1, -0.7, 1.2, 0.6};
        for(int i = 0; i < 2 * c.nx * c.ny; ++i) c.coefficients.push_back(uniform(-0.05, 0.05));
        validateDistortionRefinement(c);
        // Identity intrinsics: the pixel is the grid coordinate. A wrong span at a knot shows as a jump.
        const auto jump = [&](const std::array<double, 2>& before, const std::array<double, 2>& after) {
            const auto a = correct(c, {{1, 1, 0, 0}}, before);
            const auto b = correct(c, {{1, 1, 0, 0}}, after);
            return std::max(std::abs(a[0] - b[0]), std::abs(a[1] - b[1]));
        };
        for(int i = 1; i <= c.nx - 2; ++i) {
            const double u = c.gridBounds[0] + (i - 1) * (c.gridBounds[2] - c.gridBounds[0]) / (c.nx - 3);
            const double v = uniform(c.gridBounds[1], c.gridBounds[3]);
            CAPTURE(trial, c.nx, c.ny, i);
            CHECK(jump({{std::nextafter(u, -2.0), v}}, {{std::nextafter(u, 2.0), v}}) < 1e-12);
        }
        for(int j = 1; j <= c.ny - 2; ++j) {
            const double v = c.gridBounds[1] + (j - 1) * (c.gridBounds[3] - c.gridBounds[1]) / (c.ny - 3);
            const double u = uniform(c.gridBounds[0], c.gridBounds[2]);
            CAPTURE(trial, c.nx, c.ny, j);
            CHECK(jump({{u, std::nextafter(v, -2.0)}}, {{u, std::nextafter(v, 2.0)}}) < 1e-12);
        }
    }
}
