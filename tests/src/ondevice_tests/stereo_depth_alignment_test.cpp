/**
 * Device regression coverage for StereoDepth alignment after decimation.
 *
 * The RVC2 regression used target intrinsics as source intrinsics and scaled
 * destination intrinsics to the original stereo resolution when output size
 * was implicit. With decimation 2, this produced a 2x zoom/crop; with explicit
 * output size, a requested target principal-point shift could cancel out.
 *
 * The synthetic textured stereo pair places two squares at distinct positions
 * and depths. Assertions use their expected geometry to check depth coverage,
 * misplaced foreground and centroids on actual device output. Cases cover
 * decimation 1/2/4, both stereo cameras, implicit/explicit output sizes, targets
 * at decimated/original resolution and a (+32, +16) target-pixel shift.
 * RVC2 uses StereoDepth inputAlignTo; RVC4 uses ImageAlign. A separate case
 * checks native rectified alignment on both platforms. Run with the Catch2
 * filter [stereo-alignment] and a connected RVC2 or RVC4 device. Another case
 * checks that mesh rectification with identity calibration keeps pixel positions.
 */
#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/ImageAlign.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 720;
constexpr float FOCAL = 800.0f;
constexpr float BASELINE_CM = 7.5f;
constexpr int BACKGROUND_DISPARITY = 8;
using Matrix = std::array<std::array<float, 3>, 3>;

struct Square {
    int x;
    int y;
    int side;
    int disparity;
};

// Asymmetric placement and different depths detect shifts, zoom, cropping and swaps.
constexpr std::array<Square, 2> SQUARES = {{{256, 128, 128, 32}, {896, 448, 128, 16}}};

/** Intrinsics for a scaled target, with an optional principal-point offset in target pixels. */
Matrix intrinsics(float scale = 1.0f, float shiftX = 0.0f, float shiftY = 0.0f) {
    return {{{FOCAL * scale, 0, WIDTH * scale / 2 + shiftX}, {0, FOCAL * scale, HEIGHT * scale / 2 + shiftY}, {0, 0, 1}}};
}

/** Identity rectification and a 75 mm baseline, local to the pipeline (never EEPROM). */
dai::CalibrationHandler calibration() {
    dai::CalibrationHandler result;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const std::vector<std::vector<float>> k = {{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}};
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        result.setCameraIntrinsics(socket, k, WIDTH, HEIGHT);
        result.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
        result.setCameraType(socket, dai::CameraModel::Perspective);
    }
    result.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, identity, {-BASELINE_CM, 0, 0}, {-BASELINE_CM, 0, 0});
    result.setStereoLeft(dai::CameraBoardSocket::CAM_B, identity);
    result.setStereoRight(dai::CameraBoardSocket::CAM_C, identity);
    return result;
}

/** Deterministic textured planes rendered into left/right cameras with foreground occlusion. */
std::array<std::vector<std::uint8_t>, 2> stereoImages() {
    std::array<std::vector<std::uint8_t>, 2> images;
    for(auto& image : images) image.resize(WIDTH * HEIGHT);
    // Fixed integer PRNG rather than an implementation-dependent random distribution.
    std::uint32_t seed = 0x12345678;
    for(auto& pixel : images[0]) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        pixel = static_cast<std::uint8_t>(seed);
    }
    // Render the background first, then foreground squares (near surfaces occlude it).
    // A flat square is unsuitable for stereo matching: retain texture inside each square.
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = BACKGROUND_DISPARITY; x < WIDTH; ++x) {
            bool foreground = false;
            for(const auto& square : SQUARES) {
                if(x >= square.x && x < square.x + square.side && y >= square.y && y < square.y + square.side) foreground = true;
            }
            if(!foreground) images[1][y * WIDTH + x - BACKGROUND_DISPARITY] = images[0][y * WIDTH + x];
        }
    }
    for(const auto& square : SQUARES) {
        for(int y = square.y; y < square.y + square.side; ++y) {
            for(int x = square.x; x < square.x + square.side; ++x) {
                images[1][y * WIDTH + x - square.disparity] = images[0][y * WIDTH + x];
            }
        }
    }
    return images;
}

/** Packed (y, x) float mesh that maps every pixel to itself. */
std::vector<std::uint8_t> identityMesh(int step) {
    std::vector<float> points;
    for(int y = 0; y <= HEIGHT; y += step) {
        for(int x = 0; x <= WIDTH; x += step) {
            points.push_back(static_cast<float>(y));
            points.push_back(static_cast<float>(x));
        }
    }
    const auto* bytes = reinterpret_cast<const std::uint8_t*>(points.data());
    return {bytes, bytes + points.size() * sizeof(float)};
}

/** Host input with explicit camera geometry and storage padding required by RVC4 stereo. */
std::shared_ptr<dai::ImgFrame> frame(
    int width, int height, dai::CameraBoardSocket socket, const Matrix& k, const std::vector<std::uint8_t>& pixels, bool padRows = false) {
    auto result = std::make_shared<dai::ImgFrame>();
    result->setType(dai::ImgFrame::Type::GRAY8);
    result->setWidth(width);
    result->setHeight(height);
    result->setStride(width);
    result->setInstanceNum(static_cast<unsigned>(socket));
    result->setTransformation(dai::ImgTransformation(width, height, k));
    if(padRows) {
        auto data = pixels;
        // RVC4 stereo reads complete 32-row blocks even when the logical image height
        // is not a multiple of 32. Keep the dimensions/intrinsics at the logical size.
        data.resize(width * ((height + 31) / 32 * 32), 0);
        result->setData(std::move(data));
    } else {
        result->setData(pixels);
    }
    result->setSequenceNum(1);
    result->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    return result;
}

/** Independent scene oracle: depth coverage, misplaced foreground and centroids. */
void checkSquarePixels(const dai::ImgFrame& depth, bool right, float scale, int shiftX, int shiftY) {
    REQUIRE(depth.getType() == dai::ImgFrame::Type::RAW16);
    const auto& bytes = depth.getData();
    const auto stride = depth.getStride();
    REQUIRE(stride >= depth.getWidth() * sizeof(std::uint16_t));
    REQUIRE(bytes.size() >= stride * depth.getHeight());
    for(const auto& square : SQUARES) {
        CAPTURE(square.x, square.y, square.disparity);
        // Independent oracle: render geometry, not the firmware's homography calculation.
        const float x0 = (square.x - (right ? square.disparity : 0)) * scale + shiftX;
        const float y0 = square.y * scale + shiftY;
        const float side = square.side * scale;
        const float expectedDepth = FOCAL * BASELINE_CM * 10 / square.disparity;
        // Census/SGM and occlusions affect boundaries. Assert interiors and reject misplaced
        // foreground pixels outside a small boundary band; zeros count as interior failures.
        const float margin = std::ceil(8 * scale) + 1;
        std::size_t interior = 0, correctInterior = 0, foreground = 0, misplaced = 0;
        double sumX = 0, sumY = 0;
        for(unsigned y = 0; y < depth.getHeight(); ++y) {
            for(unsigned x = 0; x < depth.getWidth(); ++x) {
                std::uint16_t value;
                std::memcpy(&value, bytes.data() + y * stride + x * sizeof(value), sizeof(value));
                const bool isSquare = std::abs(static_cast<float>(value) - expectedDepth) < expectedDepth * 0.05f;
                if(x >= x0 + margin && x < x0 + side - margin && y >= y0 + margin && y < y0 + side - margin) {
                    ++interior;
                    if(isSquare) ++correctInterior;
                }
                if(isSquare) {
                    ++foreground;
                    sumX += x;
                    sumY += y;
                    if(x < x0 - margin || x >= x0 + side + margin || y < y0 - margin || y >= y0 + side + margin) ++misplaced;
                }
            }
        }
        CAPTURE(interior, correctInterior, foreground, misplaced, x0, y0, side);
        REQUIRE(interior > 0);
        REQUIRE(correctInterior >= interior * 0.90);
        REQUIRE(foreground > 0);
        CHECK(misplaced <= foreground * 0.03);
        CHECK(std::abs(sumX / foreground - (x0 + (side - 1) / 2)) <= margin);
        CHECK(std::abs(sumY / foreground - (y0 + (side - 1) / 2)) <= margin);
    }
}

/** Disable smoothing so pixel geometry is measured independently of post-processing. */
void configureStereo(dai::node::StereoDepth& stereo, int decimation) {
    stereo.setInputResolution(WIDTH, HEIGHT);
    stereo.useHomographyRectification(true);
    stereo.setLeftRightCheck(true);
    stereo.setSubpixel(false);
    stereo.setExtendedDisparity(false);
    stereo.setDisparityToDepthUseSpecTranslation(false);
    stereo.initialConfig->setConfidenceThreshold(245);
    auto& post = stereo.initialConfig->postProcessing;
    post.median = dai::StereoDepthConfig::MedianFilter::MEDIAN_OFF;
    post.holeFilling.enable = false;
    post.adaptiveMedianFilter.enable = false;
    post.spatialFilter.enable = false;
    post.temporalFilter.enable = false;
    post.speckleFilter.enable = false;
    post.decimationFilter.decimationFactor = decimation;
    post.decimationFilter.decimationMode = dai::StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;
}

/** Run the real device alignment path, sharing the same scene and pixel oracle on both platforms. */
std::function<void()> addAlignment(
    dai::Pipeline& pipeline, int decimation, bool right, bool explicitSize, bool fullSize, bool shifted, bool nativeOnly = false) {
    const auto platform = pipeline.getDefaultDevice()->getPlatform();
    REQUIRE((platform == dai::Platform::RVC2 || platform == dai::Platform::RVC4));
    const bool rvc4 = platform == dai::Platform::RVC4;
    // Pipeline-local calibration only: never flash or modify the device's EEPROM.
    pipeline.setCalibrationData(calibration());
    const int divisor = fullSize ? 1 : decimation;
    const float scale = 1.0f / divisor;
    const int width = WIDTH / divisor, height = HEIGHT / divisor;
    const int shiftX = shifted ? 32 : 0, shiftY = shifted ? 16 : 0;
    const auto socket = right ? dai::CameraBoardSocket::CAM_C : dai::CameraBoardSocket::CAM_B;

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    configureStereo(*stereo, decimation);
    if(explicitSize && !rvc4) stereo->setOutputSize(width, height);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    std::shared_ptr<dai::InputQueue> alignQueue;
    std::shared_ptr<dai::MessageQueue> output;
    if(nativeOnly) {
        if(rvc4) {
            // Match the StereoDepth examples: choose the rectified perspective
            // with the enum overload on RVC4, rather than the camera-socket API.
            using DepthAlign = dai::StereoDepthConfig::AlgorithmControl::DepthAlign;
            stereo->setDepthAlign(right ? DepthAlign::RECTIFIED_RIGHT : DepthAlign::RECTIFIED_LEFT);
        } else {
            stereo->setDepthAlign(socket);
        }
        output = stereo->depth.createOutputQueue();
    } else if(rvc4) {
        // RVC4 aligns depth through ImageAlign. Align from the opposite stereo
        // camera because ImageAlign rejects aligning a camera socket to itself.
        using DepthAlign = dai::StereoDepthConfig::AlgorithmControl::DepthAlign;
        stereo->setDepthAlign(right ? DepthAlign::RECTIFIED_LEFT : DepthAlign::RECTIFIED_RIGHT);
        auto align = pipeline.create<dai::node::ImageAlign>();
        stereo->depth.link(align->input);
        alignQueue = align->inputAlignTo.createInputQueue();
        if(explicitSize) align->setOutputSize(width, height);
        output = align->outputAligned.createOutputQueue();
    } else {
        alignQueue = stereo->inputAlignTo.createInputQueue();
        output = stereo->depth.createOutputQueue();
    }
    return [=] {
        CAPTURE(platform, decimation, right, explicitSize, fullSize, shifted, nativeOnly);
        const auto images = stereoImages();
        if(alignQueue) {
            alignQueue->send(frame(width, height, socket, intrinsics(scale, shiftX, shiftY), std::vector<std::uint8_t>(width * height)));
        }
        leftQueue->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_B, intrinsics(), images[0], rvc4));
        rightQueue->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_C, intrinsics(), images[1], rvc4));
        bool timedOut = false;
        auto depth = output->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(depth != nullptr);
        REQUIRE(depth->getWidth() == static_cast<unsigned>(width));
        REQUIRE(depth->getHeight() == static_cast<unsigned>(height));
        checkSquarePixels(*depth, right, scale, shiftX, shiftY);
    };
}

void runChecks(dai::Pipeline& pipeline, const std::vector<std::function<void()>>& checks) {
    pipeline.start();
    for(const auto& check : checks) check();
    pipeline.stop();
}
}  // namespace

TEST_CASE("StereoDepth aligns synthetic depth squares to target pixels", "[stereo-alignment]") {
    const auto decimation = GENERATE(1, 2, 4);
    const auto right = GENERATE(false, true);
    const auto explicitSize = GENERATE(false, true);
    dai::Pipeline pipeline;
    const auto decimatedSize = addAlignment(pipeline, decimation, right, explicitSize, false, false);
    const auto originalResolution = addAlignment(pipeline, decimation, right, explicitSize, true, false);
    const auto differentPrincipalPoint = addAlignment(pipeline, decimation, right, explicitSize, false, true);
    runChecks(pipeline, {decimatedSize, originalResolution, differentPrincipalPoint});
}

TEST_CASE("StereoDepth native alignment preserves synthetic depth squares", "[stereo-alignment]") {
    const auto right = GENERATE(false, true);
    dai::Pipeline pipeline;
    std::vector<std::function<void()>> checks;
    for(const int decimation : {1, 2, 4}) checks.push_back(addAlignment(pipeline, decimation, right, true, false, false, true));
    runChecks(pipeline, checks);
}

namespace {
/** How a frame differs from its calibrated image. ROTATED_90 has the intrinsics of ImageManip::addRotateDeg(90), not its pixels. */
enum class Turn { MIRROR, FLIP, ROTATED_180, ROTATED_90 };
enum class Target { UPRIGHT_FRAME, FLIPPED_FRAME, SOCKET };

struct FlippedCase {
    Turn turn;
    Target target;
    dai::CameraBoardSocket targetSocket;
    bool homography = true;
    bool alphaScaling = false;
    bool rgbAtRight = false;  // CAM_A sits at the position of CAM_C instead of CAM_B
    // Runs CAM_A in the pipeline with this setImageOrientation, on a device with this BoardConfig orientation
    std::optional<dai::CameraImageOrientation> cameraOrientation = std::nullopt;
    std::optional<dai::CameraImageOrientation> boardOrientation = std::nullopt;
};

/**
 * Stereo frames that are flipped by the sensor or the host: flipped pixels and intrinsics, but an unflipped calibration.
 * CAM_A sits at the position of a stereo camera, so the scene oracle of that camera holds for it.
 */
void runFlipped(const FlippedCase& testCase) {
    const auto [turn, target, targetSocket, homography, alphaScaling, rgbAtRight, cameraOrientation, boardOrientation] = testCase;
    CAPTURE(turn, target, targetSocket, homography, alphaScaling, rgbAtRight);
    CAPTURE(cameraOrientation.has_value(), cameraOrientation.value_or(dai::CameraImageOrientation::AUTO), boardOrientation.has_value());
    dai::Device::Config config;
    if(boardOrientation) config.board.camera[dai::CameraBoardSocket::CAM_A].orientation = boardOrientation;
    dai::Pipeline pipeline(std::make_shared<dai::Device>(config));
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC2) SKIP("RVC2 only: RVC4 does not flip the sensors yet");

    const auto k = intrinsics(1.0f, 20, -12);  // Off-centre, so that a flip moves the principal point
    const std::vector<std::vector<float>> calibratedK = {{k[0].begin(), k[0].end()}, {k[1].begin(), k[1].end()}, {k[2].begin(), k[2].end()}};
    auto handler = calibration();
    for(const auto socket : {dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        handler.setCameraIntrinsics(socket, calibratedK, WIDTH, HEIGHT);
    }
    handler.setDistortionCoefficients(dai::CameraBoardSocket::CAM_A, std::vector<float>(14, 0.0f));
    const std::vector<float> rgbToLeft = {rgbAtRight ? BASELINE_CM : 0, 0, 0};
    handler.setCameraExtrinsics(dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_B, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, rgbToLeft, rgbToLeft);
    pipeline.setCalibrationData(handler);
    if(cameraOrientation) {
        auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
        camera->setImageOrientation(*cameraOrientation);
        camera->requestOutput({640, 400})->createOutputQueue(1, false);
    }

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    configureStereo(*stereo, 1);
    stereo->useHomographyRectification(homography);
    stereo->setOutputSize(WIDTH, HEIGHT);
    if(alphaScaling) stereo->setAlphaScaling(0);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    std::shared_ptr<dai::InputQueue> alignQueue;
    if(target == Target::SOCKET) {
        stereo->setDepthAlign(targetSocket);
    } else {
        alignQueue = stereo->inputAlignTo.createInputQueue();
    }
    auto output = stereo->depth.createOutputQueue();
    pipeline.start();

    const bool mirror = turn == Turn::MIRROR || turn == Turn::ROTATED_180;
    const bool flip = turn == Turn::FLIP || turn == Turn::ROTATED_180;
    const auto flipPixels = [&](cv::Mat image) {
        if(mirror) cv::flip(image, image, 1);
        if(flip) cv::flip(image, image, 0);
    };
    auto turned = k;
    if(mirror) turned[0] = {-k[0][0], 0, WIDTH - 1 - k[0][2]};
    if(flip) turned[1] = {0, -k[1][1], HEIGHT - 1 - k[1][2]};
    if(turn == Turn::ROTATED_90) turned = {{{-3.5e-5f, -FOCAL, k[0][2]}, {FOCAL, -3.5e-5f, k[1][2]}, {0, 0, 1}}};

    auto images = stereoImages();
    for(auto& image : images) flipPixels(cv::Mat(HEIGHT, WIDTH, CV_8UC1, image.data()));
    if(alignQueue) {
        alignQueue->send(frame(WIDTH, HEIGHT, targetSocket, target == Target::FLIPPED_FRAME ? turned : k, std::vector<std::uint8_t>(WIDTH * HEIGHT)));
    }
    // A mirrored image has the right camera on its left side.
    (mirror ? rightQueue : leftQueue)->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_B, turned, images[0]));
    (mirror ? leftQueue : rightQueue)->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_C, turned, images[1]));
    bool timedOut = false;
    auto depth = output->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    pipeline.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(depth != nullptr);

    // Without a target frame, a stereo camera keeps the flips of its frames, and CAM_A those of its sensor readout, if it runs.
    using Orientation = dai::CameraImageOrientation;
    const auto readout = cameraOrientation == Orientation::AUTO ? boardOrientation : cameraOrientation;
    const bool socketFlipped = targetSocket == dai::CameraBoardSocket::CAM_B || readout == Orientation::ROTATE_180_DEG;
    const bool depthFlipped = (mirror || flip) && (target == Target::FLIPPED_FRAME || (target == Target::SOCKET && socketFlipped));
    const auto depthK = depth->getTransformation().getIntrinsicMatrix();
    const auto& expectedK = depthFlipped ? turned : k;
    CHECK(depthK[0][0] == Catch::Approx(expectedK[0][0]).margin(0.1));
    CHECK(depthK[0][2] == Catch::Approx(expectedK[0][2]).margin(0.1));
    CHECK(std::signbit(depthK[1][1]) == std::signbit(expectedK[1][1]));
    // Aligned to a socket, the transformation of a 1280x800 sensor squeezes the height to 720 instead of cropping it
    if(target != Target::SOCKET) {
        CHECK(depthK[1][1] == Catch::Approx(expectedK[1][1]).margin(0.1));
        CHECK(depthK[1][2] == Catch::Approx(expectedK[1][2]).margin(0.1));
    }
    if(depthFlipped) flipPixels(cv::Mat(HEIGHT, WIDTH, CV_16UC1, depth->getData().data(), depth->getStride()));
    checkSquarePixels(*depth, rgbAtRight, 1, 0, 0);
}
}  // namespace

TEST_CASE("StereoDepth follows the flips of its input and target frames", "[stereo-alignment]") {
    using Socket = dai::CameraBoardSocket;
    SECTION("180 degrees") {
        const auto target = GENERATE(Target::UPRIGHT_FRAME, Target::FLIPPED_FRAME, Target::SOCKET);
        const auto socket = GENERATE(Socket::CAM_A, Socket::CAM_B);
        runFlipped({Turn::ROTATED_180, target, socket});
    }
    SECTION("RGB at the right camera") {
        FlippedCase testCase{Turn::ROTATED_180, Target::FLIPPED_FRAME, Socket::CAM_A};
        testCase.rgbAtRight = true;
        runFlipped(testCase);
    }
    SECTION("One axis") {
        const auto turn = GENERATE(Turn::MIRROR, Turn::FLIP);
        const auto [target, socket] = GENERATE(table<Target, Socket>({{Target::FLIPPED_FRAME, Socket::CAM_A}, {Target::SOCKET, Socket::CAM_B}}));
        runFlipped({turn, target, socket});
    }
    SECTION("Mesh rectification and alpha scaling") {
        const bool alphaScaling = GENERATE(false, true);
        runFlipped({Turn::ROTATED_180, Target::FLIPPED_FRAME, Socket::CAM_A, false, alphaScaling});
    }
}

TEST_CASE("StereoDepth does not take a 90 degree rotation for a flip", "[stereo-alignment]") {
    runFlipped({Turn::ROTATED_90, Target::SOCKET, dai::CameraBoardSocket::CAM_A});
}

TEST_CASE("StereoDepth aligns to the sensor readout of a camera, also with a BoardConfig orientation", "[stereo-alignment]") {
    using Orientation = dai::CameraImageOrientation;
    {
        const auto cameras = dai::Device().getConnectedCameraFeatures();
        const auto rgb = std::find_if(cameras.begin(), cameras.end(), [](const auto& camera) { return camera.socket == dai::CameraBoardSocket::CAM_A; });
        if(rgb == cameras.end() || rgb->orientation == Orientation::ROTATE_180_DEG) SKIP("Needs a CAM_A that is not mounted rotated");
    }
    FlippedCase testCase{Turn::ROTATED_180, Target::SOCKET, dai::CameraBoardSocket::CAM_A};
    testCase.cameraOrientation = Orientation::ROTATE_180_DEG;
    runFlipped(testCase);
    testCase.boardOrientation = Orientation::ROTATE_180_DEG;
    for(const auto orientation : {Orientation::NORMAL, Orientation::AUTO}) {
        testCase.cameraOrientation = orientation;
        runFlipped(testCase);
    }
}

TEST_CASE("StereoDepth frames fit their data and transformation when decimation changes at runtime", "[stereo-decimation]") {
    dai::Pipeline pipeline;
    const bool rvc4 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
    pipeline.setCalibrationData(calibration());
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    configureStereo(*stereo, 1);
    if(rvc4) stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto configQueue = stereo->inputConfig.createInputQueue();
    std::array outputs = {stereo->depth.createOutputQueue(), stereo->disparity.createOutputQueue()};
    pipeline.start();
    const auto images = stereoImages();
    std::int64_t sequence = 0;
    for(const int decimation : {1, 2, 3, 4, 1}) {
        auto config = std::make_shared<dai::StereoDepthConfig>(*stereo->initialConfig);
        config->postProcessing.decimationFilter.decimationFactor = decimation;
        configQueue->send(config);
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        for(int pair = 0; pair < 6; ++pair) {  // More pairs than pool buffers, so that buffers of the previous size are used again
            auto left = frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_B, intrinsics(), images[0], rvc4);
            auto right = frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_C, intrinsics(), images[1], rvc4);
            ++sequence;
            for(auto& input : {left, right}) {
                input->setSequenceNum(sequence);
                input->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::milliseconds(100 * sequence)));
            }
            leftQueue->send(left);
            rightQueue->send(right);
            for(const auto& output : outputs) {
                bool timedOut = false;
                auto result = output->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
                REQUIRE_FALSE(timedOut);
                CAPTURE(decimation, pair, result->getType(), result->getWidth(), result->getHeight());
                // The new config may reach the node after this pair
                if(pair == 0) continue;
                // RVC4 pads the decimated width to a multiple of 16
                CHECK(static_cast<int>(result->getWidth()) >= WIDTH / decimation);
                CHECK(static_cast<int>(result->getWidth()) < WIDTH / decimation + 16);
                CHECK(result->getData().size() == static_cast<std::size_t>(result->getWidth() * result->getHeight() * result->getBytesPerPixel()));
                const auto [width, height] = result->transformation.getSize();
                CHECK(result->getHeight() == height);
                CHECK(result->getWidth() >= width);
                CHECK(result->getWidth() < width + (rvc4 ? 1 : 16));  // The RVC2 firmware leaves the padding out of the transformation
                if(rvc4 && output == outputs[0]) checkSquarePixels(*result, false, 1.0f / decimation, 0, 0);
            }
        }
    }
}

TEST_CASE("StereoDepth mesh rectification with identity calibration keeps pixel positions", "[stereo-alignment]") {
    const bool customMesh = GENERATE(false, true);
    CAPTURE(customMesh);
    dai::Pipeline pipeline;
    const bool rvc4 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
    pipeline.setCalibrationData(calibration());
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->setInputResolution(WIDTH, HEIGHT);
    if(customMesh) {
        const auto mesh = identityMesh(16);  // 81 points per row: packed rows that are not 16-byte aligned
        stereo->loadMeshData(mesh, mesh);
    }
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    std::array outputs = {stereo->rectifiedLeft.createOutputQueue(), stereo->rectifiedRight.createOutputQueue()};
    pipeline.start();
    auto images = stereoImages();
    leftQueue->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_B, intrinsics(), images[0], rvc4));
    rightQueue->send(frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_C, intrinsics(), images[1], rvc4));
    for(size_t side = 0; side < outputs.size(); ++side) {
        bool timedOut = false;
        auto rectified = outputs[side]->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(rectified->getWidth() == static_cast<unsigned>(WIDTH));
        REQUIRE(rectified->getHeight() == static_cast<unsigned>(HEIGHT));
        const cv::Mat output(HEIGHT, WIDTH, CV_8UC1, rectified->getData().data(), rectified->getStride());
        const cv::Mat input(HEIGHT, WIDTH, CV_8UC1, images[side].data());
        // A width/(width-1) mesh stretch moves the bottom-right tile by ~1 px; the top-left tile catches a global offset.
        constexpr int tile = 64;
        for(const cv::Point corner : {cv::Point(16, 16), cv::Point(WIDTH - tile - 16, HEIGHT - tile - 16)}) {
            cv::Mat a, b;
            output(cv::Rect(corner, cv::Size(tile, tile))).convertTo(a, CV_64F);
            input(cv::Rect(corner, cv::Size(tile, tile))).convertTo(b, CV_64F);
            const auto shift = cv::phaseCorrelate(a, b);
            CAPTURE(side, corner, shift);
            const double tolerance = customMesh && !rvc4 ? 1.5 : 0.25;  // RVC2 spreads custom mesh points over 0..width-1 (#2431): ~1 px at the bottom-right
            CHECK(std::hypot(shift.x, shift.y) < tolerance);
        }
    }
}

namespace {
/** Matcher costs far from the defaults, so a config that reaches the matcher changes the disparity of the synthetic pair. */
dai::StereoDepthConfig changedMatcherConfig(const dai::StereoDepthConfig& base, bool extended) {
    auto config = base;
    config.costAggregation.p1Config.enableAdaptive = false;
    config.costAggregation.p1Config.defaultValue = 50;
    config.costAggregation.p2Config.enableAdaptive = false;
    config.costAggregation.p2Config.defaultValue = 100;
    config.algorithmControl.enableExtended = extended;
    return config;
}

/** Disparity of the same synthetic pair before and after a runtime config, one output per pair. */
std::pair<std::vector<std::vector<std::uint8_t>>, std::vector<std::vector<std::uint8_t>>> disparityAroundRuntimeConfig(bool extended) {
    constexpr int pairs = 3;
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) SKIP("RVC4 refuses a runtime config that turns extended disparity on");
    pipeline.setCalibrationData(calibration());
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    configureStereo(*stereo, 1);
    using DepthAlign = dai::StereoDepthConfig::AlgorithmControl::DepthAlign;
    stereo->setDepthAlign(DepthAlign::RECTIFIED_LEFT);
    const auto base = *stereo->initialConfig;
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto configQueue = stereo->inputConfig.createInputQueue();
    auto disparityQueue = stereo->disparity.createOutputQueue();
    pipeline.start();
    const auto images = stereoImages();
    std::int64_t sequence = 0;
    const auto runPairs = [&]() {
        std::vector<std::vector<std::uint8_t>> outputs;
        for(int index = 0; index < pairs; ++index) {
            auto left = frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_B, intrinsics(), images[0], true);
            auto right = frame(WIDTH, HEIGHT, dai::CameraBoardSocket::CAM_C, intrinsics(), images[1], true);
            for(auto& input : {left, right}) {
                input->setSequenceNum(++sequence);
                input->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::milliseconds(100 * sequence)));
            }
            right->setSequenceNum(left->getSequenceNum());
            right->setTimestamp(left->getTimestamp());
            leftQueue->send(left);
            rightQueue->send(right);
            bool timedOut = false;
            auto disparity = disparityQueue->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            CAPTURE(index);
            REQUIRE_FALSE(timedOut);
            const auto data = disparity->getData();
            outputs.emplace_back(data.begin(), data.end());
        }
        return outputs;
    };
    auto before = runPairs();
    configQueue->send(std::make_shared<dai::StereoDepthConfig>(changedMatcherConfig(base, extended)));
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    auto after = runPairs();
    pipeline.stop();
    return {before, after};
}
}  // namespace

TEST_CASE("RVC4 StereoDepth ignores a runtime config that turns extended disparity on and keeps its frame", "[stereo-runtime-config]") {
    const auto [before, after] = disparityAroundRuntimeConfig(true);
    REQUIRE(after.size() == before.size());
    for(std::size_t index = 0; index < after.size(); ++index) {
        CAPTURE(index);
        CHECK(after[index] == before[index]);
    }
}

TEST_CASE("RVC4 StereoDepth applies the same runtime matcher config without extended disparity", "[stereo-runtime-config]") {
    const auto [before, after] = disparityAroundRuntimeConfig(false);
    REQUIRE(after.size() == before.size());
    CHECK(after.back() != before.back());
}
