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
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "opencv2/calib3d.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace {
constexpr int WIDTH = 1280;
constexpr int HEIGHT = 800;
constexpr float FOCAL = 800;
std::vector<float> distortion(float k1) {
    return {k1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
}
constexpr std::array<dai::CameraBoardSocket, 2> SOCKETS = {{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}};

dai::DistortionRefinement smoothRefinement() {
    dai::DistortionRefinement c;
    c.nx = 14;
    c.ny = 10;
    c.gridBounds = {-0.85, -0.55, 0.85, 0.55};
    for(int j = 0; j < c.ny; ++j) {
        for(int i = 0; i < c.nx; ++i) {
            c.coefficients.push_back(0.01 * std::sin(0.6 * i) * std::cos(0.5 * j));
            c.coefficients.push_back(0.008 * std::cos(0.4 * i + 0.3 * j));
        }
    }
    return c;
}

dai::CalibrationHandler calibration(int refined, float k1) {
    dai::CalibrationHandler result;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    for(const auto socket : SOCKETS) {
        result.setCameraIntrinsics(socket, {{FOCAL, 0, WIDTH / 2.0f}, {0, FOCAL, HEIGHT / 2.0f}, {0, 0, 1}}, WIDTH, HEIGHT);
        result.setDistortionCoefficients(socket, distortion(k1));
        if(refined > (socket == SOCKETS[0] ? 0 : 1)) result.setDistortionRefinement(socket, smoothRefinement());
    }
    result.setCameraExtrinsics(SOCKETS[0], SOCKETS[1], identity, {-7.5f, 0, 0}, {-7.5f, 0, 0});
    return result;
}

double pattern(double x, double y) {
    return 128 + 60 * std::sin(x / 9) * std::cos(y / 7);
}

std::shared_ptr<dai::ImgFrame> renderedFrame(const dai::CalibrationHandler& calib, dai::CameraBoardSocket socket, int scale) {
    const int width = WIDTH / scale, height = HEIGHT / scale;
    const float f = FOCAL / scale;
    const std::array<std::array<float, 3>, 3> k = {{{f, 0, width / 2.0f}, {0, f, height / 2.0f}, {0, 0, 1}}};
    const auto refinement = calib.getDistortionRefinement(socket);
    std::optional<dai::utility::DistortionRefinementEvaluator> evaluator;
    if(refinement) evaluator.emplace(*refinement, k);
    const auto coefficients = calib.getDistortionCoefficients(socket);
    const cv::Matx33d cameraMatrix(f, 0, width / 2.0, 0, f, height / 2.0, 0, 0, 1);
    std::vector<std::uint8_t> pixels(width * height);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            std::array<double, 2> p{{double(x), double(y)}};
            for(int i = 0; evaluator && i < 20; ++i) {
                const auto raw = evaluator->refine(p);
                p = {{p[0] + x - raw[0], p[1] + y - raw[1]}};
            }
            std::vector<cv::Point2d> distorted{{p[0], p[1]}}, ideal;
            cv::undistortPoints(distorted, ideal, cameraMatrix, coefficients);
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
    transformation.setDistortionCoefficients(coefficients);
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

std::vector<double> rectifiedErrors(bool refinement, int scale, const std::vector<int>& calibrations, float k1 = -0.05f, bool setCalibration = true) {
    dai::Pipeline pipeline(false);
    if(setCalibration) pipeline.setCalibrationData(calibration(calibrations.front(), k1));
    pipeline.enableDistortionRefinement(refinement);
    auto rectification = pipeline.create<dai::node::Rectification>();
    rectification->setRunOnHost(true);
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectification->input1.createInputQueue(), rectification->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {rectification->output1.createOutputQueue(), rectification->output2.createOutputQueue()};
    pipeline.start();
    std::vector<double> errors;
    for(const int refined : calibrations) {
        const auto calib = calibration(refined, k1);
        if(!errors.empty()) pipeline.setCalibrationData(calib);
        double worst = 0;
        for(int side = 0; side < 2; ++side) inputs[side]->send(renderedFrame(calib, SOCKETS[side], scale));
        for(int side = 0; side < 2; ++side) {
            bool timedOut = false;
            const auto rectified = outputs[side]->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
            REQUIRE_FALSE(timedOut);
            worst = std::max(worst, meanPatternError(*rectified, scale));
        }
        errors.push_back(worst);
    }
    pipeline.stop();
    return errors;
}
}  // namespace

TEST_CASE("Rectification with distortion refinement removes the OpenCV distortion and the refinement, also for a scaled input") {
    const int scale = GENERATE(1, 2);
    CAPTURE(scale);
    CHECK(rectifiedErrors(true, scale, {2})[0] < 2.0);
    CHECK(rectifiedErrors(false, scale, {2})[0] > 10.0);
}

TEST_CASE("Rectification uses the OpenCV model of a camera without a distortion refinement") {
    CHECK(rectifiedErrors(true, 1, {1})[0] < 2.0);
}

TEST_CASE("Rectification uses the OpenCV model when the pipeline has no calibration") {
    CHECK(rectifiedErrors(true, 1, {0}, -0.05f, false)[0] < 2);
}

TEST_CASE("Rectification follows a runtime calibration that removes or adds distortion refinements") {
    for(const auto error : rectifiedErrors(true, 1, {2, 0, 1, 2})) CHECK(error < 2.0);
}

TEST_CASE("Rectification passes an already rectified pair through unchanged while refinement is enabled") {
    const float k1 = GENERATE(-0.05f, 0.0f);
    CAPTURE(k1);
    dai::Pipeline pipeline(false);
    pipeline.setCalibrationData(calibration(2, k1));
    pipeline.enableDistortionRefinement();
    auto rectification = pipeline.create<dai::node::Rectification>();
    rectification->setRunOnHost(true);
    const std::array<std::shared_ptr<dai::InputQueue>, 2> inputs = {rectification->input1.createInputQueue(), rectification->input2.createInputQueue()};
    const std::array<std::shared_ptr<dai::MessageQueue>, 2> outputs = {rectification->output1.createOutputQueue(), rectification->output2.createOutputQueue()};
    pipeline.start();
    for(int side = 0; side < 2; ++side) {
        const auto rectified = renderedFrame(calibration(0, 0.0f), SOCKETS[side], 1);
        rectified->transformation.setDistortionCoefficients({});
        inputs[side]->send(rectified);
    }
    for(const auto& output : outputs) {
        bool timedOut = false;
        const auto frame = output->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        CHECK(meanPatternError(*frame, 1) < 0.5);
    }
    pipeline.stop();
}

TEST_CASE("A pipeline without cameras refuses to start on an invalid distortion refinement") {
    dai::Pipeline pipeline(false);
    auto eeprom = calibration(2, -0.05f).getEepromData();
    eeprom.distortionRefinements.at(SOCKETS[1]).coefficients.pop_back();
    pipeline.setCalibrationData(dai::CalibrationHandler(eeprom));
    pipeline.enableDistortionRefinement();
    pipeline.create<dai::node::Rectification>()->setRunOnHost(true);
    CHECK_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("Invalid distortion refinement of camera CAM_C"));
}

TEST_CASE("Rectification applies the distortion refinement to a pair that OpenCV alone would pass through") {
    for(const auto error : rectifiedErrors(true, 1, {2, 0, 1}, 0.0f)) CHECK(error < 2.0);
}

TEST_CASE("ImageManip follows a runtime calibration that removes or adds the distortion refinement") {
    dai::Pipeline pipeline(false);
    pipeline.setCalibrationData(calibration(1, -0.05f));
    pipeline.enableDistortionRefinement();
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setRunOnHost(true);
    manip->initialConfig->setUndistort(true);
    manip->setMaxOutputFrameSize(WIDTH * HEIGHT);
    auto input = manip->inputImage.createInputQueue();
    auto output = manip->out.createOutputQueue();
    pipeline.start();
    for(const int refined : {1, 0, 1}) {
        const auto calib = calibration(refined, -0.05f);
        pipeline.setCalibrationData(calib);
        input->send(renderedFrame(calib, SOCKETS[0], 1));
        bool timedOut = false;
        const auto frame = output->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        CAPTURE(refined);
        CHECK(meanPatternError(*frame, 1) < 2.0);
    }
    pipeline.stop();
}

TEST_CASE("ImageManip undistorts with the distortion refinement, on the luma and chroma planes") {
    const bool refinement = GENERATE(true, false);
    CAPTURE(refinement);
    const auto calib = calibration(1, -0.05f);
    dai::Pipeline pipeline(false);
    pipeline.setCalibrationData(calib);
    pipeline.enableDistortionRefinement(refinement);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setRunOnHost(true);
    manip->initialConfig->setUndistort(true);
    manip->setMaxOutputFrameSize(WIDTH * HEIGHT * 2);
    auto input = manip->inputImage.createInputQueue();
    auto output = manip->out.createOutputQueue();
    pipeline.start();
    const auto errors = [&](const std::shared_ptr<dai::ImgFrame>& luma, const dai::ImgFrame& half) {
        std::vector<std::uint8_t> data(luma->getData().begin(), luma->getData().end());
        for(const auto value : half.getData()) data.insert(data.end(), 2, value);
        luma->setType(dai::ImgFrame::Type::NV12);
        luma->fb.p2Offset = luma->fb.p3Offset = WIDTH * HEIGHT;
        luma->setData(data);
        input->send(luma);
        bool timedOut = false;
        const auto frame = output->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE_FALSE(timedOut);
        dai::ImgFrame chroma;
        chroma.setWidth(WIDTH / 2);
        chroma.setHeight(HEIGHT / 2);
        chroma.setStride(WIDTH / 2);
        std::vector<std::uint8_t> u;
        for(int y = 0; y < HEIGHT / 2; ++y) {
            for(int x = 0; x < WIDTH / 2; ++x) u.push_back(frame->getData()[frame->fb.p2Offset + y * frame->getStride() + 2 * x]);
        }
        chroma.setData(u);
        return std::array<double, 2>{{meanPatternError(*frame, 1), meanPatternError(chroma, 2)}};
    };
    for(const auto socket : {SOCKETS[0], SOCKETS[1], SOCKETS[0]}) {
        const auto [luma, chroma] = errors(renderedFrame(calib, socket, 1), *renderedFrame(calib, socket, 2));
        CAPTURE(socket, luma, chroma);
        const bool matches = refinement || socket == SOCKETS[1];
        CHECK((luma < 2.0) == matches);
        CHECK((chroma < 4.0) == matches);
    }
    const auto pinhole = calibration(0, 0.0f);
    CHECK(errors(renderedFrame(pinhole, SOCKETS[0], 1), *renderedFrame(pinhole, SOCKETS[0], 2))[0] < 2.0);
}
