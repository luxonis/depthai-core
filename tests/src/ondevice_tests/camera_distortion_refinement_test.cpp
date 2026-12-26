#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/Camera.hpp"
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

dai::CalibrationHandler calibrationWithRefinedCamB(bool stereoEnableDistortionCorrection) {
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    dai::CalibrationHandler calibration;
    calibration.setCameraIntrinsics(Socket::CAM_B, {{780, 0, 540}, {0, 780, 420}, {0, 0, 1}}, WIDTH, HEIGHT);
    calibration.setCameraIntrinsics(Socket::CAM_C, {{800, 0, 640}, {0, 800, 400}, {0, 0, 1}}, WIDTH, HEIGHT);
    for(const auto socket : {Socket::CAM_B, Socket::CAM_C}) {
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
    auto camera = pipeline.create<dai::node::Camera>()->build(socket);
    const auto request = [&](bool undistort) {
        return camera->requestOutput({WIDTH, HEIGHT}, dai::ImgFrame::Type::GRAY8, dai::ImgResizeMode::CROP, 10.0f, undistort)->createOutputQueue();
    };
    auto rawQueue = request(false);
    auto undistortedQueue = request(true);
    pipeline.start();
    std::shared_ptr<dai::ImgFrame> raw, undistorted;
    for(int i = 0; i < 10; ++i) {
        raw = receive(rawQueue);
        undistorted = receive(undistortedQueue);
    }
    for(int i = 0; i < 100 && raw->getSequenceNum() != undistorted->getSequenceNum(); ++i) {
        if(raw->getSequenceNum() < undistorted->getSequenceNum()) {
            raw = receive(rawQueue);
        } else {
            undistorted = receive(undistortedQueue);
        }
    }
    REQUIRE(raw->getSequenceNum() == undistorted->getSequenceNum());
    CHECK(raw->transformation.getDistortionCoefficients() == DISTORTION);

    const auto k = raw->transformation.getIntrinsicMatrix();
    std::vector<std::array<int, 2>> pixels;
    std::vector<std::array<double, 2>> openCv;
    for(int y = 80; y < HEIGHT - 80; y += 3) {
        for(int x = 80; x < WIDTH - 80; x += 3) {
            const double xu = (x - k[0][2]) / k[0][0], yu = (y - k[1][2]) / k[1][1], scale = 1 + K1 * (xu * xu + yu * yu);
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
    const double withRefinement = difference(dai::utility::refinePixels(linearRefinement(), k, openCv)), withoutRefinement = difference(openCv);
    CAPTURE(withRefinement, withoutRefinement);
    if(socket == Socket::CAM_B) {
        CHECK(2 * withRefinement <= withoutRefinement);
    } else {
        CHECK(2 * withoutRefinement <= withRefinement);
    }
}
