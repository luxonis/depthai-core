/**
 * Distortion refinement in StereoDepth, Rectification, ImageManip and Camera on device (RVC2 and RVC4).
 *
 * The scene is seen by two virtual pinhole cameras (f = 800 px, 1280x800, 7.5 cm baseline). The raw images come from real
 * ones: one of them has another focal length and principal point, both have radial distortion k1, and each raw pixel sits
 * where the camera's distortion refinement puts it. The refinement moves pixels by up to 15 px and changes over the
 * image, so using the wrong intrinsics for it also fails. With the refinement enabled, rectification must undo
 * all of it, and so give the true depth of textured squares at known disparities; without it, it must not. With a
 * native scale of 2 the calibration is 2560x1600 and the 1280x800 frames are a downscaled input, so the refinement must
 * follow the frame's intrinsics. stereoEnableDistortionCorrection stays false, its default, so the distortion must be
 * applied because of the refinement. The calibration exists only in the pipeline: nothing is written to the device.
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
#include <thread>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/AutoCalibration.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/DynamicCalibrationNode.hpp"
#include "depthai/pipeline/node/ImageAlign.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/MonoCamera.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr double FOCAL = 800.0;
constexpr float BASELINE_CM = 7.5f;
constexpr int BACKGROUND_DISPARITY = 8;
using Socket = dai::CameraBoardSocket;

struct Square {
    int x, y, side, disparity;
};
constexpr std::array<Square, 2> SQUARES = {{{256, 128, 128, 32}, {896, 448, 128, 16}}};

using Matrix3x3 = std::array<std::array<float, 3>, 3>;
const std::vector<std::vector<float>> IDENTITY = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

/** One camera has the virtual camera's intrinsics, the other differs: CAM_C for Rectification, whose outputs get input1's intrinsics */
struct Cameras {
    Socket differing = Socket::CAM_B;
    float k1 = 0;

    Matrix3x3 intrinsics(Socket socket) const {
        if(socket == differing) return {{{780, 0, 540}, {0, 780, 420}, {0, 0, 1}}};
        return {{{float(FOCAL), 0, WIDTH / 2.0f}, {0, float(FOCAL), HEIGHT / 2.0f}, {0, 0, 1}}};
    }
    std::vector<float> distortion() const {
        std::vector<float> coefficients(14, 0.0f);
        coefficients[0] = k1;
        return coefficients;
    }
};

/** Refinement that changes linearly over the image, in opposite directions for the two cameras */
dai::DistortionRefinement refinementOf(Socket socket) {
    const double sign = socket == Socket::CAM_B ? 1 : -1;
    dai::DistortionRefinement refinement;
    refinement.nx = 8;
    refinement.ny = 6;
    refinement.gridBounds = {-1.0, -0.7, 1.0, 0.7};
    for(int j = 0; j < refinement.ny; ++j) {
        for(int i = 0; i < refinement.nx; ++i) {
            refinement.coefficients.push_back(sign * (0.004 + 0.02 * (i - 3.5) / 3.5));
            refinement.coefficients.push_back(sign * 0.005 * (j - 2.5) / 2.5);
        }
    }
    return refinement;
}

dai::CalibrationHandler calibrationOf(const Cameras& cameras, int nativeScale, const std::vector<Socket>& refined) {
    dai::CalibrationHandler result;
    for(const auto socket : {Socket::CAM_B, Socket::CAM_C}) {
        std::vector<std::vector<float>> k;
        for(const auto& row : cameras.intrinsics(socket)) k.push_back({row[0] * nativeScale, row[1] * nativeScale, row[2] * nativeScale});
        k[2] = {0, 0, 1};
        result.setCameraIntrinsics(socket, k, WIDTH * nativeScale, HEIGHT * nativeScale);
        result.setDistortionCoefficients(socket, cameras.distortion());
        result.setCameraType(socket, dai::CameraModel::Perspective);
    }
    result.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, IDENTITY, {-BASELINE_CM, 0, 0}, {-BASELINE_CM, 0, 0});
    result.setStereoLeft(Socket::CAM_B, IDENTITY);
    result.setStereoRight(Socket::CAM_C, IDENTITY);
    for(const auto socket : refined) result.setDistortionRefinement(socket, refinementOf(socket));
    return result;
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

/** The raw image that a camera of the calibration takes of the scene in the virtual image */
std::shared_ptr<dai::ImgFrame> rawFrame(const std::vector<std::uint8_t>& image, const Cameras& cameras, Socket socket, bool refined) {
    const auto k = cameras.intrinsics(socket);
    std::vector<std::array<double, 2>> target, pixels;
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = 0; x < WIDTH; ++x) target.push_back({{double(x), double(y)}});
    }
    pixels = target;
    const auto refinement = refinementOf(socket);
    for(int iteration = 0; refined && iteration < 8; ++iteration) {  // Inverts the refinement: pixels become what the OpenCV model predicts
        const auto moved = dai::utility::refinePixels(refinement, k, pixels);
        for(std::size_t i = 0; i < pixels.size(); ++i) {
            for(int axis = 0; axis < 2; ++axis) pixels[i][axis] += target[i][axis] - moved[i][axis];
        }
    }
    const auto at = [&](int x, int y) { return float(image[std::clamp(y, 0, HEIGHT - 1) * WIDTH + std::clamp(x, 0, WIDTH - 1)]); };
    std::vector<std::uint8_t> raw;
    raw.reserve(image.size());
    for(const auto& pixel : pixels) {
        const double xd = (pixel[0] - k[0][2]) / k[0][0], yd = (pixel[1] - k[1][2]) / k[1][1];
        double xu = xd, yu = yd;
        for(int i = 0; i < 20; ++i) {  // Inverts xd = xu * (1 + k1 * r^2)
            const double scale = 1 + cameras.k1 * (xu * xu + yu * yu);
            xu = xd / scale;
            yu = yd / scale;
        }
        const double sx = xu * FOCAL + WIDTH / 2.0, sy = yu * FOCAL + HEIGHT / 2.0;
        const int x0 = static_cast<int>(std::floor(sx)), y0 = static_cast<int>(std::floor(sy));
        const float tx = float(sx - x0), ty = float(sy - y0);
        const float value = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
        raw.push_back(static_cast<std::uint8_t>(std::lround(value)));
    }
    const dai::Extrinsics pose(IDENTITY, dai::Point3f(socket == Socket::CAM_B ? -BASELINE_CM : 0, 0, 0), Socket::CAM_C);
    auto result = std::make_shared<dai::ImgFrame>();
    result->setType(dai::ImgFrame::Type::GRAY8);
    result->setWidth(WIDTH);
    result->setHeight(HEIGHT);
    result->setStride(WIDTH);
    result->setInstanceNum(static_cast<unsigned>(socket));
    result->setTransformation(dai::ImgTransformation(WIDTH, HEIGHT, k, dai::CameraModel::Perspective, cameras.distortion(), pose));
    result->setData(raw);
    result->setSequenceNum(1);
    result->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    return result;
}

/** Smallest share of a square's interior whose depth is within 5 %, for depth aligned to the camera view */
double squareMatch(const dai::ImgFrame& depth, Socket view = Socket::CAM_C) {
    REQUIRE(depth.getType() == dai::ImgFrame::Type::RAW16);
    REQUIRE(depth.getWidth() == static_cast<unsigned>(WIDTH));
    REQUIRE(depth.getHeight() == static_cast<unsigned>(HEIGHT));
    const auto& bytes = depth.getData();
    const auto k = depth.transformation.getIntrinsicMatrix();  // RVC2 rectifies to the right camera's intrinsics, RVC4 to a mix of both
    CAPTURE(k);
    double worst = 1;
    for(const auto& square : SQUARES) {
        CAPTURE(square.x, square.y, square.disparity);
        const float expected = FOCAL * BASELINE_CM * 10 / square.disparity;
        const int x0 = square.x - (view == Socket::CAM_C ? square.disparity : 0), margin = 9;
        std::size_t interior = 0, correct = 0;
        for(int y = square.y + margin; y < square.y + square.side - margin; ++y) {
            for(int x = x0 + margin; x < x0 + square.side - margin; ++x) {
                const auto u = std::lround((x - WIDTH / 2.0) / FOCAL * k[0][0] + k[0][2]), v = std::lround((y - HEIGHT / 2.0) / FOCAL * k[1][1] + k[1][2]);
                std::uint16_t value;
                std::memcpy(&value, bytes.data() + v * depth.getStride() + u * sizeof(value), sizeof(value));
                ++interior;
                if(std::abs(value - expected) < expected * 0.05f) ++correct;
            }
        }
        worst = std::min(worst, double(correct) / interior);
    }
    return worst;
}

std::shared_ptr<dai::ImgFrame> receive(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}

const std::vector<Socket> BOTH = {Socket::CAM_B, Socket::CAM_C};

bool contains(const std::vector<Socket>& sockets, Socket socket) {
    return std::find(sockets.begin(), sockets.end(), socket) != sockets.end();
}

/**
 * Squares with the right depth, for each calibration in turn on one running pipeline. A calibration is the list of cameras
 * that have a refinement, in the calibration and in the raw images
 */
std::vector<double> stereoMatches(bool refinement, int nativeScale, float k1, const std::vector<std::vector<Socket>>& calibrations) {
    const Cameras cameras{Socket::CAM_B, k1};
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf(cameras, nativeScale, calibrations.front()));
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
    std::vector<double> matches;
    for(const auto& refined : calibrations) {
        if(!matches.empty()) pipeline.setCalibrationData(calibrationOf(cameras, nativeScale, refined));
        leftQueue->send(rawFrame(images[0], cameras, Socket::CAM_B, contains(refined, Socket::CAM_B)));
        rightQueue->send(rawFrame(images[1], cameras, Socket::CAM_C, contains(refined, Socket::CAM_C)));
        matches.push_back(squareMatch(*receive(output)));
    }
    CHECK(pipeline.isRunning());
    pipeline.stop();
    return matches;
}

/** Largest mean difference between the rectified and the virtual images, for each calibration in turn as in stereoMatches */
std::vector<double> rectificationErrors(bool refinement, float k1, const std::vector<std::vector<Socket>>& calibrations) {
    const Cameras cameras{Socket::CAM_C, k1};
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf(cameras, 1, calibrations.front()));
    pipeline.enableDistortionRefinement(refinement);
    auto rectification = pipeline.create<dai::node::Rectification>();
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectification->input1.createInputQueue(), rectification->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {rectification->output1.createOutputQueue(), rectification->output2.createOutputQueue()};
    pipeline.start();
    const auto images = stereoImages();
    std::vector<double> errors;
    for(const auto& refined : calibrations) {
        if(!errors.empty()) pipeline.setCalibrationData(calibrationOf(cameras, 1, refined));
        for(int side = 0; side < 2; ++side) inputs[side]->send(rawFrame(images[side], cameras, BOTH[side], contains(refined, BOTH[side])));
        double worst = 0;
        for(int side = 0; side < 2; ++side) {
            const auto rectified = receive(outputs[side]);
            double error = 0;
            int count = 0;
            for(int y = 64; y < HEIGHT - 64; ++y) {
                for(int x = 160; x < WIDTH - 160; ++x, ++count)
                    error += std::abs(rectified->getData()[y * rectified->getStride() + x] - images[side][y * WIDTH + x]);
            }
            worst = std::max(worst, error / count);
        }
        errors.push_back(worst);
    }
    pipeline.stop();
    return errors;
}
}  // namespace

TEST_CASE("StereoDepth applies the distortion refinement on top of OpenCV, also for a scaled input", "[distortion_refinement]") {
    const int nativeScale = GENERATE(1, 2);
    const float k1 = GENERATE(0.0f, -0.1f);
    CAPTURE(nativeScale, k1);
    CHECK(stereoMatches(true, nativeScale, k1, {BOTH})[0] >= 0.75);  // RVC2 matches ~80 % of the near square also without any refinement
    CHECK(stereoMatches(false, nativeScale, k1, {BOTH})[0] < 0.5);
}

TEST_CASE("StereoDepth uses the OpenCV model of a camera without a distortion refinement", "[distortion_refinement]") {
    CHECK(stereoMatches(true, 1, -0.1f, {{Socket::CAM_B}})[0] >= 0.75);
    CHECK(stereoMatches(false, 1, -0.1f, {{Socket::CAM_B}})[0] < 0.5);
}

TEST_CASE("StereoDepth follows a runtime calibration that removes or adds distortion refinements", "[distortion_refinement]") {
    const auto matches = stereoMatches(true, 1, 0.0f, {BOTH, {}, {Socket::CAM_C}, BOTH});  // k1 = 0: without any refinement, RVC2 ignores the distortion
    CAPTURE(matches);
    CHECK(*std::min_element(matches.begin(), matches.end()) >= 0.75);
}

TEST_CASE("Rectification on device applies the distortion refinement and follows a runtime calibration", "[distortion_refinement]") {
    const float k1 = GENERATE(0.0f, -0.1f);
    CAPTURE(k1);
    const auto errors = rectificationErrors(true, k1, {BOTH, {}, {Socket::CAM_C}, BOTH});
    CAPTURE(errors);
    CHECK(*std::max_element(errors.begin(), errors.end()) < 10);  // Two bilinear resamplings of the texture
    CHECK(rectificationErrors(false, k1, {BOTH})[0] > 20);
}

TEST_CASE("Rectification on device does not refine an already rectified pair", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf({Socket::CAM_C, -0.1f}, 1, BOTH));
    pipeline.enableDistortionRefinement();
    auto rectification = pipeline.create<dai::node::Rectification>();
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectification->input1.createInputQueue(), rectification->input2.createInputQueue()};
    auto output = rectification->output1.createOutputQueue();
    pipeline.start();
    const auto images = stereoImages();
    const Cameras rectified{Socket::AUTO, 0.0f};  // Both cameras have the virtual camera's intrinsics
    for(int side = 0; side < 2; ++side) inputs[side]->send(rawFrame(images[side], rectified, BOTH[side], false));
    const auto frame = receive(output);
    for(int y = 64; y < HEIGHT - 64; y += 8) {
        const auto row = frame->getData().begin() + y * frame->getStride();
        REQUIRE(std::equal(row, row + WIDTH, images[0].begin() + y * WIDTH));
    }
    pipeline.stop();
}

TEST_CASE("MonoCamera and StereoDepth run with refinement enabled on a calibration without refinements", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC2) SKIP("MonoCamera is for RVC2");
    pipeline.setCalibrationData(calibrationOf({}, 1, {}));
    pipeline.enableDistortionRefinement();
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    for(const auto socket : BOTH) {
        auto mono = pipeline.create<dai::node::MonoCamera>();
        mono->setBoardSocket(socket);
        mono->setResolution(dai::MonoCameraProperties::SensorResolution::THE_400_P);
        mono->out.link(socket == Socket::CAM_B ? stereo->left : stereo->right);
    }
    auto output = stereo->depth.createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 10; ++i) receive(output);
    CHECK(pipeline.isRunning());
}

TEST_CASE("StereoDepth aligns depth to a raw camera while refinement is enabled", "[distortion_refinement]") {
    const auto refined = GENERATE(std::vector<Socket>{}, BOTH);
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf({}, 1, refined));
    pipeline.enableDistortionRefinement();
    pipeline.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);  // It could flash the calibration of this test
    auto stereo = pipeline.create<dai::node::StereoDepth>()->build(true);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::LEFT);
    auto output = stereo->depth.createOutputQueue();
    pipeline.start();
    receive(output);
    CHECK(pipeline.isRunning());
}

TEST_CASE("Depth lines up with an undistorted image, and both have the distortion refinement", "[distortion_refinement]") {
    const Cameras cameras{Socket::CAM_B, -0.1f};
    const bool refinement = GENERATE(true, false);
    CAPTURE(refinement);
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf(cameras, 1, BOTH));
    pipeline.enableDistortionRefinement(refinement);
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->setInputResolution(WIDTH, HEIGHT);
    stereo->setLeftRightCheck(true);
    stereo->initialConfig->setConfidenceThreshold(245);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_RIGHT);  // ImageAlign moves it to CAM_B
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->initialConfig->setUndistort(true);
    manip->setMaxOutputFrameSize(WIDTH * HEIGHT * 3 / 2);
    auto align = pipeline.create<dai::node::ImageAlign>();
    stereo->depth.link(align->input);
    manip->out.link(align->inputAlignTo);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto imageQueue = manip->inputImage.createInputQueue();
    auto undistorted = manip->out.createOutputQueue();
    auto aligned = align->outputAligned.createOutputQueue();
    pipeline.start();
    const auto images = stereoImages();
    const auto left = rawFrame(images[0], cameras, Socket::CAM_B, true);
    imageQueue->send(left);
    leftQueue->send(left);
    rightQueue->send(rawFrame(images[1], cameras, Socket::CAM_C, true));

    const auto image = receive(undistorted);
    const auto k = image->transformation.getIntrinsicMatrix();
    double error = 0;
    int count = 0;
    for(int y = 80; y < HEIGHT - 80; ++y) {
        for(int x = 160; x < WIDTH - 160; ++x, ++count) {
            const auto u = std::lround((x - WIDTH / 2.0) / FOCAL * k[0][0] + k[0][2]), v = std::lround((y - HEIGHT / 2.0) / FOCAL * k[1][1] + k[1][2]);
            error += std::abs(image->getData()[v * image->getStride() + u] - images[0][y * WIDTH + x]);
        }
    }
    const double match = squareMatch(*receive(aligned), Socket::CAM_B);
    CAPTURE(error / count, match);
    CHECK((error / count < 15) == refinement);  // The rounding to a pixel and two bilinear resamplings of the texture
    CHECK((match >= 0.7) == refinement);
}

TEST_CASE("The undistorted output of a Camera has the distortion refinement", "[distortion_refinement]") {
    const auto socket = GENERATE(Socket::CAM_B, Socket::CAM_C);  // Only CAM_B has a refinement
    CAPTURE(socket);
    const Cameras cameras{Socket::CAM_B, -0.1f};
    dai::Pipeline pipeline;
    auto eeprom = calibrationOf(cameras, 1, {Socket::CAM_B}).getEepromData();
    eeprom.stereoEnableDistortionCorrection = socket == Socket::CAM_C;  // RVC2 needs it to undistort a camera without a refinement
    pipeline.setCalibrationData(dai::CalibrationHandler(eeprom));
    pipeline.enableDistortionRefinement();
    pipeline.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);
    auto camera = pipeline.create<dai::node::Camera>()->build(socket);
    const auto request = [&](bool undistort) {
        return camera->requestOutput({WIDTH, HEIGHT}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 10.0f, undistort)->createOutputQueue();
    };
    auto rawQueue = request(false);
    auto undistortedQueue = request(true);
    pipeline.start();
    std::shared_ptr<dai::ImgFrame> raw, undistorted;
    for(int i = 0; i < 10; ++i) {  // Lets the exposure settle
        raw = receive(rawQueue);
        undistorted = receive(undistortedQueue);
    }
    for(int i = 0; i < 100 && raw->getSequenceNum() != undistorted->getSequenceNum(); ++i) {  // Either queue can drop frames
        if(raw->getSequenceNum() < undistorted->getSequenceNum()) {
            raw = receive(rawQueue);
        } else {
            undistorted = receive(undistortedQueue);
        }
    }
    REQUIRE(raw->getSequenceNum() == undistorted->getSequenceNum());
    CHECK(raw->transformation.getDistortionCoefficients() == cameras.distortion());

    const auto k = raw->transformation.getIntrinsicMatrix();
    std::vector<std::array<int, 2>> pixels;
    std::vector<std::array<double, 2>> openCv;
    for(int y = 80; y < HEIGHT - 80; y += 3) {
        for(int x = 80; x < WIDTH - 80; x += 3) {
            const double xu = (x - k[0][2]) / k[0][0], yu = (y - k[1][2]) / k[1][1], scale = 1 + cameras.k1 * (xu * xu + yu * yu);
            pixels.push_back({{x, y}});
            openCv.push_back({{xu * scale * k[0][0] + k[0][2], yu * scale * k[1][1] + k[1][2]}});
        }
    }
    const auto difference = [&](const std::vector<std::array<double, 2>>& source) {
        const auto at = [&](int x, int y) { return double(raw->getData()[std::clamp(y, 0, HEIGHT - 1) * raw->getStride() + std::clamp(x, 0, WIDTH - 1)]); };
        double sum = 0;
        for(std::size_t i = 0; i < source.size(); ++i) {
            const int x0 = int(std::floor(source[i][0])), y0 = int(std::floor(source[i][1]));
            const double tx = source[i][0] - x0, ty = source[i][1] - y0;
            const double value = (at(x0, y0) * (1 - tx) + at(x0 + 1, y0) * tx) * (1 - ty) + (at(x0, y0 + 1) * (1 - tx) + at(x0 + 1, y0 + 1) * tx) * ty;
            sum += std::abs(value - undistorted->getData()[pixels[i][1] * undistorted->getStride() + pixels[i][0]]);
        }
        return sum / source.size();
    };
    const double withRefinement = difference(dai::utility::refinePixels(refinementOf(socket), k, openCv)), withoutRefinement = difference(openCv);
    CAPTURE(withRefinement, withoutRefinement);
    if(socket == Socket::CAM_B) {
        CHECK(2 * withRefinement <= withoutRefinement);  // Both are 0 when the camera sees one flat colour
    } else {
        CHECK(2 * withoutRefinement <= withRefinement);
    }
}

TEST_CASE("The pipeline refuses to start when StereoDepth cannot apply distortion refinements", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationOf({}, 1, BOTH));
    auto stereo = pipeline.create<dai::node::StereoDepth>()->build(true);
    pipeline.enableDistortionRefinement();
    stereo->enableDistortionCorrection(false);
    REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("homography rectification"));
}

#ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
TEST_CASE("DynamicCalibration runs with distortion refinements and keeps them when it applies a calibration", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    auto calibration = calibrationOf({}, 1, BOTH);
    pipeline.setCalibrationData(calibration);
    pipeline.enableDistortionRefinement();
    auto dynamicCalibration = pipeline.create<dai::node::DynamicCalibration>();
    pipeline.create<dai::node::Camera>()->build(Socket::CAM_B)->requestOutput({1280, 800})->link(dynamicCalibration->left);
    pipeline.create<dai::node::Camera>()->build(Socket::CAM_C)->requestOutput({1280, 800})->link(dynamicCalibration->right);
    auto control = dynamicCalibration->inputControl.createInputQueue();
    pipeline.start();

    calibration.updateCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, IDENTITY, {-BASELINE_CM - 1, 0, 0});
    control->send(dai::DynamicCalibrationControl::applyCalibration(calibration, false));  // Runtime only, not flashed
    const auto device = pipeline.getDefaultDevice();
    const auto baseline = [&] { return device->getCalibration().getCameraTranslationVector(Socket::CAM_B, Socket::CAM_C, false)[0]; };
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
    while(baseline() != Catch::Approx(-BASELINE_CM - 1) && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    REQUIRE(baseline() == Catch::Approx(-BASELINE_CM - 1));
    for(const auto socket : BOTH) {
        const auto kept = device->getCalibration().getDistortionRefinement(socket);
        REQUIRE(kept.has_value());
        CHECK(kept->coefficients == refinementOf(socket).coefficients);
    }
    CHECK(pipeline.isRunning());
}

TEST_CASE("Implicit AutoCalibration stays on with distortion refinements", "[distortion_refinement]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getStereoPairs().size() != 1) SKIP("Implicit AutoCalibration needs a device with one stereo pair");
    pipeline.setCalibrationData(calibrationOf({}, 1, BOTH));
    pipeline.enableDistortionRefinement();
    pipeline.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::ON_START);
    auto stereo = pipeline.create<dai::node::StereoDepth>()->build(true);
    auto output = stereo->depth.createOutputQueue();
    pipeline.build();
    std::shared_ptr<dai::node::AutoCalibration> autoCalibration;
    for(const auto& node : pipeline.getAllNodes()) {
        if(auto found = std::dynamic_pointer_cast<dai::node::AutoCalibration>(node)) autoCalibration = found;
    }
    REQUIRE(autoCalibration != nullptr);
    autoCalibration->initialConfig->flashCalibration = false;  // The calibration of this test must not reach the EEPROM
    pipeline.start();
    receive(output);
    CHECK(pipeline.isRunning());
}
#endif
