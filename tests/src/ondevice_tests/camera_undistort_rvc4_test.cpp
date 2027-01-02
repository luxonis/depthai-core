#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
const std::array<std::array<float, 3>, 3> INTRINSICS = {{{780, 0, 640}, {0, 780, 400}, {0, 0, 1}}};

double picture(double x, double y) {
    return 128 + 50 * std::sin(x / 5) + 50 * std::sin(y / 5);
}

std::shared_ptr<dai::ImgFrame> pictureFrame(float k1) {
    std::vector<std::uint8_t> nv12(WIDTH * HEIGHT * 3 / 2, 128);
    for(int y = 0; y < HEIGHT; ++y) {
        for(int x = 0; x < WIDTH; ++x) nv12[y * WIDTH + x] = static_cast<std::uint8_t>(std::lround(picture(x, y)));
    }
    const auto now = std::chrono::steady_clock::now();
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setData(std::move(nv12));
    frame->setType(dai::ImgFrame::Type::NV12).setSize(WIDTH, HEIGHT);
    frame->setInstanceNum(static_cast<unsigned>(dai::CameraBoardSocket::CAM_B));
    frame->setTimestamp(now);
    frame->setTimestampDevice(now);
    frame->setTransformation({WIDTH, HEIGHT, INTRINSICS, dai::CameraModel::Perspective, {k1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}});
    return frame;
}

double differenceToOpenCv(const dai::ImgFrame& undistorted, float k1) {
    const auto& k = INTRINSICS;
    double sum = 0;
    int count = 0;
    for(int y = 80; y < HEIGHT - 80; y += 3) {
        for(int x = 80; x < WIDTH - 80; x += 3) {
            const double xu = (x - k[0][2]) / k[0][0];
            const double yu = (y - k[1][2]) / k[1][1];
            const double scale = 1 + k1 * (xu * xu + yu * yu);
            sum += std::abs(picture(xu * scale * k[0][0] + k[0][2], yu * scale * k[1][1] + k[1][2]) - undistorted.getData()[y * undistorted.getStride() + x]);
            ++count;
        }
    }
    return sum / count;
}
}  // namespace

TEST_CASE("The undistorted output of a Camera follows a change of the distortion during the run") {
    dai::Pipeline pipeline;
    pipeline.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);
    auto liveQueue = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C)->requestOutput({WIDTH, HEIGHT})->createOutputQueue();
    auto camera = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    camera->properties.mockIspWidth = WIDTH;
    camera->properties.mockIspHeight = HEIGHT;
    camera->properties.mockIspFps = 10;
    auto pictureQueue = camera->mockIsp.createInputQueue();
    auto undistortedQueue = camera->requestOutput({WIDTH, HEIGHT}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 10.0f, true)->createOutputQueue();
    pipeline.start();
    bool timedOut = false;
    REQUIRE(liveQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut) != nullptr);
    for(const float k1 : {-0.1f, -0.2f, -0.1f}) {
        pictureQueue->send(pictureFrame(k1));
        const auto undistorted = undistortedQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        REQUIRE(undistorted != nullptr);
        CAPTURE(k1);
        CHECK(undistorted->transformation.getDistortionCoefficients().empty());
        CHECK(differenceToOpenCv(*undistorted, k1) < 2);
    }
}
