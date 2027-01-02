#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr float K1 = -0.1f;
const std::vector<float> DISTORTION = {K1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
using Socket = dai::CameraBoardSocket;

dai::DistortionRefinement linearRefinement() {
    dai::DistortionRefinement refinement;
    refinement.nx = 8;
    refinement.ny = 6;
    refinement.gridBounds = {-1.0, -0.7, 1.0, 0.7};
    for(int j = 0; j < refinement.ny; ++j) {
        for(int i = 0; i < refinement.nx; ++i) {
            refinement.coefficients.push_back(0.004 + 0.02 * (i - 3.5) / 3.5);
            refinement.coefficients.push_back(0.005 * (j - 2.5) / 2.5);
        }
    }
    return refinement;
}

std::array<std::array<float, 3>, 3> intrinsics(Socket socket) {
    if(socket == Socket::CAM_B) return {{{780, 0, 540}, {0, 780, 420}, {0, 0, 1}}};
    return {{{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}};
}

double picture(double x, double y) {
    return 128 + 50 * std::sin(x / 5) + 50 * std::sin(y / 5);
}

std::shared_ptr<dai::ImgFrame> pictureFrame(Socket socket) {
    std::vector<std::uint8_t> nv12(WIDTH * HEIGHT * 3 / 2, 128);
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = 0; x < WIDTH; ++x) nv12[y * WIDTH + x] = static_cast<std::uint8_t>(std::lround(picture(x, y)));
    }
    const auto now = std::chrono::steady_clock::now();
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setData(std::move(nv12));
    frame->setType(dai::ImgFrame::Type::NV12).setSize(WIDTH, HEIGHT);
    frame->setInstanceNum(static_cast<unsigned>(socket));
    frame->setTimestamp(now);
    frame->setTimestampDevice(now);
    frame->setTransformation({WIDTH, HEIGHT, intrinsics(socket), dai::CameraModel::Perspective, DISTORTION});
    return frame;
}

dai::CalibrationHandler calibrationWithRefinedCamB(bool stereoEnableDistortionCorrection) {
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    dai::CalibrationHandler calibration;
    for(const auto socket : {Socket::CAM_B, Socket::CAM_C}) {
        const auto k = intrinsics(socket);
        calibration.setCameraIntrinsics(socket, {{k[0].begin(), k[0].end()}, {k[1].begin(), k[1].end()}, {k[2].begin(), k[2].end()}}, WIDTH, HEIGHT);
        calibration.setDistortionCoefficients(socket, DISTORTION);
        calibration.setCameraType(socket, dai::CameraModel::Perspective);
    }
    calibration.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, identity, {-7.5f, 0, 0}, {-7.5f, 0, 0});
    calibration.setDistortionRefinement(Socket::CAM_B, linearRefinement());
    auto eeprom = calibration.getEepromData();
    eeprom.stereoEnableDistortionCorrection = stereoEnableDistortionCorrection;
    return dai::CalibrationHandler(eeprom);
}

std::shared_ptr<dai::ImgFrame> receive(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}
}  // namespace

TEST_CASE("The undistorted output of a Camera has the distortion refinement", "[distortion_refinement]") {
    const auto socket = GENERATE(Socket::CAM_B, Socket::CAM_C);
    CAPTURE(socket);
    dai::Pipeline pipeline;
    pipeline.setCalibrationData(calibrationWithRefinedCamB(socket == Socket::CAM_C));
    pipeline.enableDistortionRefinement();
    pipeline.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);
    const auto request = [](dai::node::Camera& camera, bool undistort) {
        return camera.requestOutput({WIDTH, HEIGHT}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 10.0f, undistort)->createOutputQueue();
    };
    const auto liveSocket = socket == Socket::CAM_B ? Socket::CAM_C : Socket::CAM_B;
    auto liveCamera = pipeline.create<dai::node::Camera>()->build(liveSocket);
    auto liveQueue = request(*liveCamera, false);
    auto camera = pipeline.create<dai::node::Camera>()->build(socket);
    camera->properties.mockIspWidth = WIDTH;
    camera->properties.mockIspHeight = HEIGHT;
    camera->properties.mockIspFps = 10;
    auto pictureQueue = camera->mockIsp.createInputQueue();
    auto rawQueue = request(*camera, false);
    auto undistortedQueue = request(*camera, true);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::node::ImageManip::Backend::GPU);
    manip->initialConfig->setUndistort(true);
    manip->setMaxOutputFrameSize(WIDTH * HEIGHT * 3 / 2);
    auto manipPictureQueue = manip->inputImage.createInputQueue();
    auto manipQueue = manip->out.createOutputQueue();
    pipeline.start();
    const auto live = receive(liveQueue);
    CHECK(live->getInstanceNum() == static_cast<unsigned>(liveSocket));
    CHECK(live->transformation.getDistortionCoefficients() == DISTORTION);
    pictureQueue->send(pictureFrame(socket));
    manipPictureQueue->send(pictureFrame(socket));
    const auto raw = receive(rawQueue);
    CHECK(raw->transformation.getDistortionCoefficients() == DISTORTION);

    const auto k = raw->transformation.getIntrinsicMatrix();
    std::vector<std::array<double, 2>> pixels, openCv;
    for(int y = 80; y < HEIGHT - 80; y += 3) {
        for(int x = 80; x < WIDTH - 80; x += 3) {
            const double xu = (x - k[0][2]) / k[0][0], yu = (y - k[1][2]) / k[1][1], scale = 1 + K1 * (xu * xu + yu * yu);
            pixels.push_back({{double(x), double(y)}});
            openCv.push_back({{xu * scale * k[0][0] + k[0][2], yu * scale * k[1][1] + k[1][2]}});
        }
    }
    const auto difference = [&](const dai::ImgFrame& frame, const std::vector<std::array<double, 2>>& source) {
        double sum = 0;
        for(std::size_t i = 0; i < source.size(); ++i) {
            sum += std::abs(picture(source[i][0], source[i][1]) - frame.getData()[int(pixels[i][1]) * frame.getStride() + int(pixels[i][0])]);
        }
        return sum / source.size();
    };
    CHECK(difference(*raw, pixels) < 10);
    const auto refined = dai::utility::refinePixels(linearRefinement(), k, openCv);
    for(const auto& queue : {undistortedQueue, manipQueue}) {
        const bool fromImageManip = queue == manipQueue;
        const auto undistorted = receive(queue);
        const double withRefinement = difference(*undistorted, refined), withoutRefinement = difference(*undistorted, openCv);
        CAPTURE(fromImageManip, withRefinement, withoutRefinement);
        CHECK((socket == Socket::CAM_B ? withRefinement : withoutRefinement) < 2);
        CHECK((socket == Socket::CAM_B ? withoutRefinement : withRefinement) > 10);
    }
}
