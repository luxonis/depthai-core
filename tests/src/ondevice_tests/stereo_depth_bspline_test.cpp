/**
 * B-spline rectification on device (RVC2 and RVC4).
 *
 * The synthetic cameras are pinhole (f = 800 px, 1280x800, 7.5 cm baseline) with an OpenCV model of zero distortion.
 * The raw left image is shifted 4 px right and the raw right image 2 px left of what that OpenCV model predicts, and
 * each camera's B-spline correction holds exactly that shift. BSPLINE rectification must undo it and give the true
 * depth of textured squares at known disparities; OPENCV must not. With a native scale of 2 the calibration is
 * 2560x1600 and the 1280x800 frames are a downscaled input, so the correction must follow the frame's intrinsics. The
 * calibration exists only in the pipeline: nothing is written to the device. Run with the Catch2 filter [bspline] on an
 * RVC2 or RVC4 device.
 */
#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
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

dai::CalibrationHandler pinholeCalibration(int scale) {
    dai::CalibrationHandler result;
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        result.setCameraIntrinsics(socket, pinholeK(scale), WIDTH * scale, HEIGHT * scale);
        result.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
        result.setCameraType(socket, dai::CameraModel::Perspective);
    }
    result.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, IDENTITY, {-BASELINE_CM, 0, 0}, {-BASELINE_CM, 0, 0});
    result.setStereoLeft(dai::CameraBoardSocket::CAM_B, IDENTITY);
    result.setStereoRight(dai::CameraBoardSocket::CAM_C, IDENTITY);
    return result;
}

/** Correction that moves every pixel the OpenCV model predicts by shift pixels to the right (at the 1280x800 frames) */
dai::BsplineCameraCalibration shiftCorrection(int shift, int scale) {
    dai::BsplineCameraCalibration correction;
    correction.width = WIDTH * scale;
    correction.height = HEIGHT * scale;
    correction.nx = 8;
    correction.ny = 6;
    correction.gridBounds = {-WIDTH / 2 / FOCAL, -HEIGHT / 2 / FOCAL, WIDTH / 2 / FOCAL, HEIGHT / 2 / FOCAL};
    for(int i = 0; i < correction.nx * correction.ny; ++i) {
        correction.controlPoints.push_back(shift / FOCAL);
        correction.controlPoints.push_back(0);
    }
    return correction;
}

/** Textured background at a fixed disparity, with textured squares in front of it. */
std::array<std::vector<std::uint8_t>, 2> stereoImages() {
    std::array<std::vector<std::uint8_t>, 2> images;
    for(auto& image : images) image.resize(WIDTH * HEIGHT);
    std::uint32_t seed = 0x12345678;
    for(auto& pixel : images[0]) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        pixel = static_cast<std::uint8_t>(seed);
    }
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

/** The raw image of a camera whose pixels sit shift pixels right of where the OpenCV model predicts */
std::vector<std::uint8_t> shifted(const std::vector<std::uint8_t>& image, int shift) {
    std::vector<std::uint8_t> raw(image.size());
    for(int y = 0; y < HEIGHT; ++y)
        for(int x = 0; x < WIDTH; ++x) raw[y * WIDTH + x] = image[y * WIDTH + std::clamp(x - shift, 0, WIDTH - 1)];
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

/** Depth of the synthetic pair, or nullptr if the device gives none. */
std::shared_ptr<dai::ImgFrame> runStereo(dai::StereoDepthProperties::RectificationModel model, bool withCorrections = true, int nativeScale = 1) {
    dai::Pipeline pipeline;
    auto calibration = pinholeCalibration(nativeScale);
    if(withCorrections) {
        calibration.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, shiftCorrection(LEFT_SHIFT, nativeScale));
        calibration.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_C, shiftCorrection(RIGHT_SHIFT, nativeScale));
    }
    pipeline.setCalibrationData(calibration);  // pipeline-local only, never the device's storage

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->setInputResolution(WIDTH, HEIGHT);
    stereo->setRectificationModel(model);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_RIGHT);
    stereo->setLeftRightCheck(true);
    stereo->setSubpixel(false);
    stereo->initialConfig->setConfidenceThreshold(245);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto output = stereo->depth.createOutputQueue();
    std::shared_ptr<dai::ImgFrame> depth;
    try {
        pipeline.start();
        const auto images = stereoImages();
        leftQueue->send(frame(dai::CameraBoardSocket::CAM_B, shifted(images[0], LEFT_SHIFT)));
        rightQueue->send(frame(dai::CameraBoardSocket::CAM_C, shifted(images[1], RIGHT_SHIFT)));
        bool timedOut = false;
        depth = output->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    } catch(const std::exception&) {
        if(withCorrections) throw;
    }
    pipeline.stop();
    return depth;
}
}  // namespace

TEST_CASE("StereoDepth with BSPLINE undoes the B-spline correction on top of OpenCV, also for a scaled input", "[bspline]") {
    using Model = dai::StereoDepthProperties::RectificationModel;
    const int nativeScale = GENERATE(1, 2);
    CAPTURE(nativeScale);
    const auto corrected = runStereo(Model::BSPLINE, true, nativeScale);
    REQUIRE(corrected != nullptr);
    CHECK(squareMatch(*corrected) >= 0.80);  // RVC2 matches ~85 % of the near square on an exact pair
    const auto opencvOnly = runStereo(Model::OPENCV, true, nativeScale);
    REQUIRE(opencvOnly != nullptr);
    CHECK(squareMatch(*opencvOnly) < 0.5);  // 6 px of extra disparity puts the depth 16-27 % off
}

TEST_CASE("BSPLINE without corrections gives no depth instead of falling back to OPENCV", "[bspline]") {
    REQUIRE(runStereo(dai::StereoDepthProperties::RectificationModel::BSPLINE, false) == nullptr);
}
