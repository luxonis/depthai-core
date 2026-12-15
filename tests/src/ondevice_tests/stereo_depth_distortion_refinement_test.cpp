/**
 * Distortion refinement in StereoDepth on device (RVC2 and RVC4).
 *
 * The synthetic cameras are pinhole (f = 800 px, 1280x800, 7.5 cm baseline) with an OpenCV model of radial distortion
 * k1. The raw left image is shifted 4 px right and the raw right image 2 px left of what that OpenCV model predicts,
 * and each camera's distortion refinement holds exactly that shift. With the refinement enabled, rectification must undo
 * both and give the true depth of textured squares at known disparities; without it, it must not. With a native scale
 * of 2 the calibration is 2560x1600 and the 1280x800 frames are a downscaled input, so the refinement must follow the
 * frame's intrinsics. stereoEnableDistortionCorrection stays false, its default, so the distortion must be applied
 * because of the refinement. The calibration exists only in the pipeline: nothing is written to the device. Run with
 * the Catch2 filter [distortion_refinement] on an RVC2 or RVC4 device.
 */
#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/ImageAlign.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr double FOCAL = 800.0;
constexpr float BASELINE_CM = 7.5f;
constexpr int BACKGROUND_DISPARITY = 8;
constexpr int LEFT_SHIFT = 4, RIGHT_SHIFT = -2;

struct Square {
    int x, y, side, disparity;
};
constexpr std::array<Square, 2> SQUARES = {{{256, 128, 128, 32}, {896, 448, 128, 16}}};

std::vector<std::vector<float>> pinholeK(int scale = 1) {
    return {{float(FOCAL * scale), 0, WIDTH * scale / 2.0f}, {0, float(FOCAL * scale), HEIGHT * scale / 2.0f}, {0, 0, 1}};
}
const std::vector<std::vector<float>> IDENTITY = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

dai::CalibrationHandler pinholeCalibration(int scale, float k1) {
    dai::CalibrationHandler result;
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        result.setCameraIntrinsics(socket, pinholeK(scale), WIDTH * scale, HEIGHT * scale);
        std::vector<float> distortion(14, 0.0f);
        distortion[0] = k1;
        result.setDistortionCoefficients(socket, distortion);
        result.setCameraType(socket, dai::CameraModel::Perspective);
    }
    result.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, IDENTITY, {-BASELINE_CM, 0, 0}, {-BASELINE_CM, 0, 0});
    result.setStereoLeft(dai::CameraBoardSocket::CAM_B, IDENTITY);
    result.setStereoRight(dai::CameraBoardSocket::CAM_C, IDENTITY);
    return result;
}

/** Refinement that moves every pixel the OpenCV model predicts by shift pixels to the right (at the 1280x800 frames) */
dai::DistortionRefinement shiftRefinement(int shift) {
    dai::DistortionRefinement refinement;
    refinement.nx = 8;
    refinement.ny = 6;
    refinement.gridBounds = {-WIDTH / 2 / FOCAL, -HEIGHT / 2 / FOCAL, WIDTH / 2 / FOCAL, HEIGHT / 2 / FOCAL};
    for(int i = 0; i < refinement.nx * refinement.ny; ++i) {
        refinement.controlPoints.push_back(shift / FOCAL);
        refinement.controlPoints.push_back(0);
    }
    return refinement;
}

/** Smooth random texture (noise on a 4 px grid, bilinear), so that the sub-pixel resampling of rectification keeps the left and right images alike */
std::vector<std::uint8_t> texture() {
    constexpr int CELL = 4;
    const int gw = WIDTH / CELL + 2, gh = HEIGHT / CELL + 2;
    std::vector<float> grid(gw * gh);
    std::uint32_t seed = 0x12345678;
    for(auto& value : grid) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        value = static_cast<float>(seed & 0xFF);
    }
    std::vector<std::uint8_t> image(WIDTH * HEIGHT);
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = 0; x < WIDTH; ++x) {
            const int gx = x / CELL, gy = y / CELL;
            const float tx = float(x % CELL) / CELL, ty = float(y % CELL) / CELL;
            const float top = grid[gy * gw + gx] * (1 - tx) + grid[gy * gw + gx + 1] * tx;
            const float bottom = grid[(gy + 1) * gw + gx] * (1 - tx) + grid[(gy + 1) * gw + gx + 1] * tx;
            image[y * WIDTH + x] = static_cast<std::uint8_t>(top * (1 - ty) + bottom * ty);
        }
    }
    return image;
}

/** Textured background at a fixed disparity, with textured squares in front of it. */
std::array<std::vector<std::uint8_t>, 2> stereoImages() {
    std::array<std::vector<std::uint8_t>, 2> images{texture(), std::vector<std::uint8_t>(WIDTH * HEIGHT)};
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = BACKGROUND_DISPARITY; x < WIDTH; ++x) images[1][y * WIDTH + x - BACKGROUND_DISPARITY] = images[0][y * WIDTH + x];
    }
    for(const auto& square : SQUARES) {
        for(int y = square.y; y < square.y + square.side; ++y) {
            for(int x = square.x; x < square.x + square.side; ++x) images[1][y * WIDTH + x - square.disparity] = images[0][y * WIDTH + x];
        }
    }
    return images;
}

/** The raw image of a camera with radial distortion k1 whose pixels sit shift pixels right of where its OpenCV model predicts */
std::vector<std::uint8_t> rawImage(const std::vector<std::uint8_t>& image, int shift, float k1) {
    std::vector<std::uint8_t> raw(image.size());
    const auto at = [&](int x, int y) { return float(image[std::clamp(y, 0, HEIGHT - 1) * WIDTH + std::clamp(x, 0, WIDTH - 1)]); };
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = 0; x < WIDTH; ++x) {
            const double xd = (x - shift - WIDTH / 2.0) / FOCAL, yd = (y - HEIGHT / 2.0) / FOCAL;
            double xu = xd, yu = yd;
            for(int i = 0; i < 20; ++i) {  // Inverts xd = xu * (1 + k1 * r^2)
                const double scale = 1 + k1 * (xu * xu + yu * yu);
                xu = xd / scale;
                yu = yd / scale;
            }
            const double sx = xu * FOCAL + WIDTH / 2.0, sy = yu * FOCAL + HEIGHT / 2.0;
            const int x0 = static_cast<int>(std::floor(sx)), y0 = static_cast<int>(std::floor(sy));
            const float tx = float(sx - x0), ty = float(sy - y0);
            const float value = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
            raw[y * WIDTH + x] = static_cast<std::uint8_t>(std::lround(value));
        }
    }
    return raw;
}

std::shared_ptr<dai::ImgFrame> frame(dai::CameraBoardSocket socket, const std::vector<std::uint8_t>& pixels) {
    auto result = std::make_shared<dai::ImgFrame>();
    result->setType(dai::ImgFrame::Type::GRAY8);
    result->setWidth(WIDTH);
    result->setHeight(HEIGHT);
    result->setStride(WIDTH);
    result->setInstanceNum(static_cast<unsigned>(socket));
    const auto K = pinholeK();
    std::array<std::array<float, 3>, 3> k{};
    for(int i = 0; i < 3; ++i)
        for(int j = 0; j < 3; ++j) k[i][j] = K[i][j];
    result->setTransformation(dai::ImgTransformation(WIDTH, HEIGHT, k));
    result->setData(pixels);
    result->setSequenceNum(1);
    result->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    return result;
}

/** Smallest share of a square's interior whose depth is within 5 %, aligned to the right camera */
double squareMatch(const dai::ImgFrame& depth) {
    REQUIRE(depth.getType() == dai::ImgFrame::Type::RAW16);
    REQUIRE(depth.getWidth() == static_cast<unsigned>(WIDTH));
    REQUIRE(depth.getHeight() == static_cast<unsigned>(HEIGHT));
    const auto& bytes = depth.getData();
    double worst = 1;
    for(const auto& square : SQUARES) {
        CAPTURE(square.x, square.y, square.disparity);
        const float expected = FOCAL * BASELINE_CM * 10 / square.disparity;
        const int x0 = square.x - square.disparity, margin = 9;
        std::size_t interior = 0, correct = 0;
        for(int y = square.y + margin; y < square.y + square.side - margin; ++y) {
            for(int x = x0 + margin; x < x0 + square.side - margin; ++x) {
                std::uint16_t value;
                std::memcpy(&value, bytes.data() + y * depth.getStride() + x * sizeof(value), sizeof(value));
                ++interior;
                if(std::abs(value - expected) < expected * 0.05f) ++correct;
            }
        }
        worst = std::min(worst, double(correct) / interior);
    }
    return worst;
}

dai::CalibrationHandler calibrationWithRefinements(int nativeScale, float k1) {
    auto calibration = pinholeCalibration(nativeScale, k1);
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_B, shiftRefinement(LEFT_SHIFT));
    calibration.setDistortionRefinement(dai::CameraBoardSocket::CAM_C, shiftRefinement(RIGHT_SHIFT));
    return calibration;
}

/** Depth of the synthetic pair. Without refineRight, the right camera has no refinement and its OpenCV model is exact */
std::shared_ptr<dai::ImgFrame> runStereo(bool refinement, int nativeScale, float k1, bool refineRight = true) {
    dai::Pipeline pipeline;
    auto calibration = calibrationWithRefinements(nativeScale, k1);
    if(!refineRight) calibration.clearDistortionRefinement(dai::CameraBoardSocket::CAM_C);
    pipeline.setCalibrationData(calibration);  // pipeline-local only, never the device's storage
    pipeline.enableDistortionRefinement(refinement);

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->setInputResolution(WIDTH, HEIGHT);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_RIGHT);
    stereo->setLeftRightCheck(true);
    stereo->setSubpixel(false);
    stereo->initialConfig->setConfidenceThreshold(245);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto output = stereo->depth.createOutputQueue();
    pipeline.start();
    const auto images = stereoImages();
    leftQueue->send(frame(dai::CameraBoardSocket::CAM_B, rawImage(images[0], LEFT_SHIFT, k1)));
    rightQueue->send(frame(dai::CameraBoardSocket::CAM_C, rawImage(images[1], refineRight ? RIGHT_SHIFT : 0, k1)));
    bool timedOut = false;
    auto depth = output->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    pipeline.stop();
    REQUIRE(depth != nullptr);
    return depth;
}
}  // namespace

TEST_CASE("StereoDepth applies the distortion refinement on top of OpenCV, also for a scaled input", "[distortion_refinement]") {
    const int nativeScale = GENERATE(1, 2);
    const float k1 = GENERATE(0.0f, -0.1f);
    CAPTURE(nativeScale, k1);
    CHECK(squareMatch(*runStereo(true, nativeScale, k1)) >= 0.80);  // RVC2 matches ~85 % of the near square on an exact pair
    CHECK(squareMatch(*runStereo(false, nativeScale, k1)) < 0.5);   // 6 px of extra disparity puts the depth 16-27 % off
}

TEST_CASE("StereoDepth uses the OpenCV model of a camera without a distortion refinement", "[distortion_refinement]") {
    CHECK(squareMatch(*runStereo(true, 1, -0.1f, false)) >= 0.80);
    CHECK(squareMatch(*runStereo(false, 1, -0.1f, false)) < 0.5);
}

TEST_CASE("Only a camera without a distortion refinement may undistort while refinement is enabled", "[distortion_refinement]") {
    const auto socket = GENERATE(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C);
    auto calibration = calibrationWithRefinements(1, -0.1f);
    calibration.clearDistortionRefinement(dai::CameraBoardSocket::CAM_C);
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibration);
    pipeline.enableDistortionRefinement();
    auto queue = pipeline.create<dai::node::Camera>()
                     ->build(socket)
                     ->requestOutput({640, 400}, std::nullopt, dai::ImgResizeMode::CROP, std::nullopt, true)
                     ->createOutputQueue();
    if(socket == dai::CameraBoardSocket::CAM_B) {
        REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("the undistortion of CAM_B"));
    } else {
        pipeline.start();
        CHECK(queue->get<dai::ImgFrame>() != nullptr);
    }
}

TEST_CASE("The pipeline refuses to start when distortion refinement cannot apply everywhere", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    const auto calibration = calibrationWithRefinements(1, 0.0f);
    auto stereo = pipeline.create<dai::node::StereoDepth>()->build(true);
    pipeline.enableDistortionRefinement();

    SECTION("a node does not apply refinements") {
        pipeline.setCalibrationData(calibration);
        pipeline.create<dai::node::ImageAlign>();
        REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("ImageAlign does not apply it"));
    }
    SECTION("StereoDepth aligns depth to an unrectified image") {
        pipeline.setCalibrationData(calibration);
        stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::LEFT);
        REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("depth alignment to an unrectified image"));
    }
    SECTION("StereoDepth rectifies with a homography") {
        pipeline.setCalibrationData(calibration);
        stereo->enableDistortionCorrection(false);
        REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("homography rectification"));
    }
}
