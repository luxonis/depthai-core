#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "utility/BsplineUtils.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr float FOCAL = 800;
const std::vector<float> DISTORTION = {-0.05f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr std::array<dai::CameraBoardSocket, 2> SOCKETS = {{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}};

dai::BsplineCameraCalibration distortedLens() {
    dai::BsplineCameraCalibration lens;
    lens.width = WIDTH;
    lens.height = HEIGHT;
    lens.nx = 20;
    lens.ny = 12;
    lens.fovXDegrees = 106;
    lens.intrinsics = {760., 765., 650., 395.};
    for(int i = 0; i < 2 * lens.nx * lens.ny; ++i) lens.controlPoints.push_back(0.03 * std::sin(0.7 * i + 0.3));
    return lens;
}

dai::CalibrationHandler calibration() {
    dai::CalibrationHandler result;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for(const auto socket : SOCKETS) {
        result.setCameraIntrinsics(socket, {{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}}, WIDTH, HEIGHT);
        result.setDistortionCoefficients(socket, DISTORTION);
        result.setBsplineCameraCalibration(socket, distortedLens());
    }
    result.setCameraExtrinsics(SOCKETS[0], SOCKETS[1], identity, {-7.5f, 0, 0}, {-7.5f, 0, 0});
    return result;
}

double pattern(double x, double y) {
    return 128 + 60 * std::sin(x / 9) * std::cos(y / 7);
}

std::shared_ptr<dai::ImgFrame> renderedFrame(const dai::CalibrationHandler& calib, dai::CameraBoardSocket socket, int scale, bool raw) {
    const int width = WIDTH / scale, height = HEIGHT / scale;
    const float f = FOCAL / scale;
    const std::array<std::array<float, 3>, 3> k = {{{f, 0, width / 2.0f}, {0, f, height / 2.0f}, {0, 0, 1}}};
    const auto lens = *calib.getBsplineCameraCalibration(socket, k, width, height);
    std::vector<std::uint8_t> pixels(width * height);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            const auto ray = dai::utility::unprojectBspline(lens, {{double(x), double(y)}});
            const double rx = f * ray[0] / ray[2] + width / 2.0, ry = f * ray[1] / ray[2] + height / 2.0;
            pixels[y * width + x] = static_cast<std::uint8_t>(std::lround(pattern(rx * scale, ry * scale)));
        }
    }
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::GRAY8);
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setStride(width);
    frame->setInstanceNum(static_cast<unsigned>(socket));
    dai::ImgTransformation transformation(width, height, k);
    transformation.setDistortionCoefficients(raw ? DISTORTION : std::vector<float>(DISTORTION.size(), 0.0f));
    transformation.setExtrinsics(dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, dai::Point3f(socket == SOCKETS[0] ? -7.5f : 0.0f, 0, 0), SOCKETS[1]));
    frame->setTransformation(transformation);
    frame->setData(pixels);
    frame->setSequenceNum(1);
    frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
    return frame;
}

double meanPatternError(const dai::ImgFrame& rectified, int scale) {
    const int width = static_cast<int>(rectified.getWidth()), height = static_cast<int>(rectified.getHeight()), margin = 40 / scale;
    double error = 0;
    int count = 0;
    for(int y = margin; y < height - margin; ++y) {
        for(int x = margin; x < width - margin; ++x) {
            error += std::abs(rectified.getData()[y * rectified.getStride() + x] - pattern(double(x) * scale, double(y) * scale));
            ++count;
        }
    }
    return error / count;
}

double rectifiedError(dai::RectificationModel model, int scale, bool raw = true) {
    dai::Pipeline pipeline(false);
    const auto calib = calibration();
    pipeline.setCalibrationData(calib);
    auto rectification = pipeline.create<dai::node::Rectification>();
    rectification->setRunOnHost(true);
    rectification->setRectificationModel(model);
    auto input1 = rectification->input1.createInputQueue();
    auto input2 = rectification->input2.createInputQueue();
    auto output1 = rectification->output1.createOutputQueue();
    auto output2 = rectification->output2.createOutputQueue();
    pipeline.start();
    input1->send(renderedFrame(calib, SOCKETS[0], scale, raw));
    input2->send(renderedFrame(calib, SOCKETS[1], scale, raw));
    bool timedOut = false;
    const auto rectified1 = output1->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    const auto rectified2 = output2->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    pipeline.stop();
    return std::max(meanPatternError(*rectified1, scale), meanPatternError(*rectified2, scale));
}
}  // namespace

TEST_CASE("Rectification with BSPLINE removes the B-spline lens distortion, also for a scaled input") {
    const int scale = GENERATE(1, 2);
    CAPTURE(scale);
    CHECK(rectifiedError(dai::RectificationModel::BSPLINE, scale) < 2.0);
    CHECK(rectifiedError(dai::RectificationModel::OPENCV, scale) > 10.0);
}

TEST_CASE("Rectification with BSPLINE does not apply the lens model to undistorted frames") {
    CHECK(rectifiedError(dai::RectificationModel::BSPLINE, 1, false) == Catch::Approx(rectifiedError(dai::RectificationModel::OPENCV, 1, false)));
}
