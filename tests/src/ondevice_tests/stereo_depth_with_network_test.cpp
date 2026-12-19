/**
 * Device regression coverage for StereoDepth next to a NeuralNetwork.
 *
 * On RVC2, StereoDepth produced only zeros, with normal FPS and nothing logged, as soon
 * as a NeuralNetwork ran in the same pipeline: the network blob was received into DDR
 * memory that the pipeline expects to find zeroed at boot, and the rectifier built itself
 * from that memory. The test guards that behaviour as a user sees it, not the memory
 * state: it fails on the firmware that showed it and passes once the rectifier
 * initializes its members or XLink keeps its buffers out of the pipeline's memory. The
 * synthetic textured stereo pair keeps the check independent of the scene; the network
 * runs on CAM_A and does not touch the depth. Both rectification paths are covered. Run
 * with a connected RVC2 or RVC4 device.
 */
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/modelzoo/Zoo.hpp"
#include "depthai/nn_archive/NNArchive.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/DetectionNetwork.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 720;
constexpr float FOCAL = 800.0f;
constexpr float BASELINE_CM = 7.5f;
constexpr int DISPARITY = 8;
constexpr float EXPECTED_DEPTH_MM = FOCAL * BASELINE_CM * 10 / DISPARITY;
constexpr int FRAME_PAIRS = 20;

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

/** A deterministic textured plane at one disparity, rendered into the left and right camera. */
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
        for(int x = DISPARITY; x < WIDTH; ++x) images[1][y * WIDTH + x - DISPARITY] = images[0][y * WIDTH + x];
    }
    return images;
}

/** Host input with explicit camera geometry and the row padding that RVC4 stereo reads. */
std::shared_ptr<dai::ImgFrame> frame(dai::CameraBoardSocket socket, const std::vector<std::uint8_t>& pixels, int sequence, bool padRows) {
    auto result = std::make_shared<dai::ImgFrame>();
    result->setType(dai::ImgFrame::Type::GRAY8);
    result->setWidth(WIDTH);
    result->setHeight(HEIGHT);
    result->setStride(WIDTH);
    result->setInstanceNum(static_cast<unsigned>(socket));
    const std::array<std::array<float, 3>, 3> k = {{{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}}};
    result->setTransformation(dai::ImgTransformation(WIDTH, HEIGHT, k));
    if(padRows) {
        auto data = pixels;
        data.resize(WIDTH * ((HEIGHT + 31) / 32 * 32), 0);
        result->setData(std::move(data));
    } else {
        result->setData(pixels);
    }
    result->setSequenceNum(sequence);
    result->setTimestamp(std::chrono::steady_clock::now());
    return result;
}

/** The share of pixels within 5 % of the plane's depth. */
double planeShare(const dai::ImgFrame& depth) {
    REQUIRE(depth.getType() == dai::ImgFrame::Type::RAW16);
    const auto& bytes = depth.getData();
    const auto stride = depth.getStride();
    REQUIRE(stride >= depth.getWidth() * sizeof(std::uint16_t));
    REQUIRE(bytes.size() >= stride * depth.getHeight());
    std::size_t onPlane = 0;
    for(unsigned y = 0; y < depth.getHeight(); ++y) {
        for(unsigned x = 0; x < depth.getWidth(); ++x) {
            std::uint16_t value;
            std::memcpy(&value, bytes.data() + y * stride + x * sizeof(value), sizeof(value));
            if(std::abs(static_cast<float>(value) - EXPECTED_DEPTH_MM) < EXPECTED_DEPTH_MM * 0.05f) ++onPlane;
        }
    }
    return static_cast<double>(onPlane) / (static_cast<double>(depth.getWidth()) * depth.getHeight());
}
}  // namespace

TEST_CASE("StereoDepth keeps its depth while a NeuralNetwork runs in the same pipeline", "[stereo-network]") {
    const bool homography = GENERATE(true, false);
    CAPTURE(homography);
    dai::Pipeline pipeline;
    const auto device = pipeline.getDefaultDevice();
    const auto platform = device->getPlatform();
    REQUIRE((platform == dai::Platform::RVC2 || platform == dai::Platform::RVC4));
    const bool rvc4 = platform == dai::Platform::RVC4;
    pipeline.setCalibrationData(calibration());

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    stereo->setInputResolution(WIDTH, HEIGHT);
    stereo->useHomographyRectification(homography);
    stereo->setLeftRightCheck(true);
    stereo->setSubpixel(false);
    stereo->setExtendedDisparity(false);
    stereo->setDisparityToDepthUseSpecTranslation(false);
    stereo->initialConfig->setConfidenceThreshold(245);
    auto leftQueue = stereo->left.createInputQueue();
    auto rightQueue = stereo->right.createInputQueue();
    auto depthQueue = stereo->depth.createOutputQueue(4, false);

    auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto network = pipeline.create<dai::node::DetectionNetwork>();
    const dai::NNModelDescription model{"yolov6-nano", device->getPlatformAsString()};
    network->build(camera, dai::NNArchive(dai::getModelFromZoo(model)));
    auto detectionsQueue = network->out.createOutputQueue(8, false);

    pipeline.start();
    const auto images = stereoImages();
    for(int sequence = 0; sequence < FRAME_PAIRS; ++sequence) {
        leftQueue->send(frame(dai::CameraBoardSocket::CAM_B, images[0], sequence, rvc4));
        rightQueue->send(frame(dai::CameraBoardSocket::CAM_C, images[1], sequence, rvc4));
        bool timedOut = false;
        auto depth = depthQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(depth != nullptr);
        CAPTURE(sequence);
        REQUIRE(planeShare(*depth) > 0.5);
    }
    bool timedOut = false;
    REQUIRE(detectionsQueue->get<dai::ImgDetections>(std::chrono::seconds(15), timedOut) != nullptr);
    REQUIRE_FALSE(timedOut);
    pipeline.stop();
}
