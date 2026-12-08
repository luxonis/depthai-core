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
#include "opencv2/calib3d.hpp"
#include "utility/BsplineUtils.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr float FOCAL = 800;
const std::vector<float> DISTORTION = {-0.05f, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
constexpr std::array<dai::CameraBoardSocket, 2> SOCKETS = {{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}};

/** Smooth correction of up to ~8 px: where the raw pixel sits relative to the OpenCV model */
dai::BsplineCameraCalibration smoothCorrection() {
    dai::BsplineCameraCalibration c;
    c.width = WIDTH;
    c.height = HEIGHT;
    c.nx = 14;
    c.ny = 10;
    c.gridBounds = {-0.85, -0.55, 0.85, 0.55};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            c.controlPoints.push_back(0.01 * std::sin(0.6 * i) * std::cos(0.5 * j));
            c.controlPoints.push_back(0.008 * std::cos(0.4 * i + 0.3 * j));
        }
    }
    return c;
}

dai::CalibrationHandler calibration() {
    dai::CalibrationHandler result;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for(const auto socket : SOCKETS) {
        result.setCameraIntrinsics(socket, {{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}}, WIDTH, HEIGHT);
        result.setDistortionCoefficients(socket, DISTORTION);
        result.setBsplineCameraCalibration(socket, smoothCorrection());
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
    const auto correction = *calib.getBsplineCameraCalibration(socket);
    const std::array<double, 4> intrinsics{{f, f, width / 2.0, height / 2.0}};
    const cv::Matx33d cameraMatrix(f, 0, width / 2.0, 0, f, height / 2.0, 0, 0, 1);
    std::vector<std::uint8_t> pixels(width * height);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            // OpenCV pixel p whose corrected pixel is (x, y), then the pinhole pixel the OpenCV model maps it from
            std::array<double, 2> p{{double(x), double(y)}};
            for(int i = 0; i < 20; ++i) {
                const auto raw = dai::utility::correctBspline(correction, intrinsics, p);
                p = {{p[0] + x - raw[0], p[1] + y - raw[1]}};
            }
            std::vector<cv::Point2d> distorted{{p[0], p[1]}}, ideal;
            cv::undistortPoints(distorted, ideal, cameraMatrix, DISTORTION);
            const double rx = f * ideal[0].x + width / 2.0, ry = f * ideal[0].y + height / 2.0;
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

TEST_CASE("Rectification with BSPLINE removes the OpenCV distortion and the B-spline correction, also for a scaled input") {
    const int scale = GENERATE(1, 2);
    CAPTURE(scale);
    CHECK(rectifiedError(dai::RectificationModel::BSPLINE, scale) < 2.0);
    CHECK(rectifiedError(dai::RectificationModel::OPENCV, scale) > 10.0);
}

TEST_CASE("Rectification with BSPLINE does not apply the correction to undistorted frames") {
    CHECK(rectifiedError(dai::RectificationModel::BSPLINE, 1, false) == Catch::Approx(rectifiedError(dai::RectificationModel::OPENCV, 1, false)));
}
