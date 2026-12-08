/**
 * With enableBsplineCorrection the Camera applies the B-spline correction to every frame, and StereoDepth with the plain
 * OpenCV model then rectifies exactly like StereoDepth with BSPLINE on the raw frames. Both paths run in one pipeline on
 * the same sensor frames with the same stored coefficients, so their rectified images must match; OPENCV on the raw
 * frames must not. The correction is synthetic (a smooth field of up to ~4 px) and exists only in the pipeline's
 * calibration: nothing is written to the device. Needs an RVC4 stereo device with a calibration and a textured scene.
 */
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <memory>

#include "depthai/capabilities/ImgFrameCapability.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"

namespace {
constexpr int WIDTH = 1280, HEIGHT = 800;

dai::BsplineCameraCalibration smoothCorrection(double sign) {
    dai::BsplineCameraCalibration c;
    c.width = WIDTH;
    c.height = HEIGHT;
    c.nx = 12;
    c.ny = 8;
    c.gridBounds = {-0.9, -0.6, 0.9, 0.6};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            c.controlPoints.push_back(sign * 0.005 * (1 + std::sin(0.7 * i) * std::cos(0.5 * j)));
            c.controlPoints.push_back(0.003 * std::cos(0.6 * i + 0.4 * j));
        }
    }
    return c;
}

dai::Node::Output* output(dai::node::Camera& camera, bool corrected) {
    dai::ImgFrameCapability capability;
    capability.size.fixed({WIDTH, HEIGHT});
    capability.type = dai::ImgFrame::Type::GRAY8;
    capability.enableBsplineCorrection = corrected;
    return camera.requestOutput(capability, false);
}

/** Mean absolute pixel difference of two frames inside a margin that both rectifications fill */
double meanDifference(const dai::ImgFrame& a, const dai::ImgFrame& b) {
    REQUIRE(a.getWidth() == b.getWidth());
    REQUIRE(a.getHeight() == b.getHeight());
    const int margin = 80;
    double sum = 0;
    int count = 0;
    for(int y = margin; y < static_cast<int>(a.getHeight()) - margin; ++y) {
        for(int x = margin; x < static_cast<int>(a.getWidth()) - margin; ++x) {
            sum += std::abs(int(a.getData()[y * a.getStride() + x]) - int(b.getData()[y * b.getStride() + x]));
            ++count;
        }
    }
    return sum / count;
}
}  // namespace

TEST_CASE("Camera B-spline correction plus OPENCV rectification equals BSPLINE rectification of raw frames", "[bspline]") {
    dai::Pipeline pipeline;
    auto calibration = pipeline.getDefaultDevice()->readCalibration();
    calibration.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_B, smoothCorrection(1));
    calibration.setBsplineCameraCalibration(dai::CameraBoardSocket::CAM_C, smoothCorrection(-1));
    pipeline.setCalibrationData(calibration);  // pipeline-local only, never the device's storage

    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    using Model = dai::StereoDepthProperties::RectificationModel;
    const auto stereo = [&](bool corrected, Model model) {
        auto node = pipeline.create<dai::node::StereoDepth>();
        node->setRectificationModel(model);
        output(*left, corrected)->link(node->left);
        output(*right, corrected)->link(node->right);
        return node->rectifiedLeft.createOutputQueue(8, true);
    };
    auto inStereo = stereo(false, Model::BSPLINE);    // raw frames, correction in the mesh
    auto inCamera = stereo(true, Model::OPENCV);      // corrected frames, plain OpenCV mesh
    auto uncorrected = stereo(false, Model::OPENCV);  // neither
    pipeline.start();

    double cameraVsMesh = 0, rawVsMesh = 0;
    int compared = 0;
    for(int attempt = 0; attempt < 200 && compared < 10; ++attempt) {
        auto b = inStereo->get<dai::ImgFrame>();
        auto c = inCamera->get<dai::ImgFrame>();
        auto none = uncorrected->get<dai::ImgFrame>();
        // The same sensor frame on all three paths: catch up the lagging queues
        while(c->getSequenceNum() < b->getSequenceNum()) c = inCamera->get<dai::ImgFrame>();
        while(none->getSequenceNum() < b->getSequenceNum()) none = uncorrected->get<dai::ImgFrame>();
        if(attempt < 30 || c->getSequenceNum() != b->getSequenceNum() || none->getSequenceNum() != b->getSequenceNum()) continue;  // AE settles first
        cameraVsMesh += meanDifference(*c, *b);
        rawVsMesh += meanDifference(*none, *b);
        ++compared;
    }
    pipeline.stop();
    REQUIRE(compared >= 5);
    cameraVsMesh /= compared;
    rawVsMesh /= compared;
    CAPTURE(cameraVsMesh, rawVsMesh, compared);
    CHECK(cameraVsMesh < 0.5 * rawVsMesh);  // the corrected path resamples twice, the mesh path once
    CHECK(rawVsMesh > 1.0);                 // the scene has texture, so a ~4 px shift is visible
}
