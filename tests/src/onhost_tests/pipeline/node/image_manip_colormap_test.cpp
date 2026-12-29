#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"

namespace {

void checkColormap(dai::ImgFrame::Type outputType, int width = 640, int height = 400) {
    using Type = dai::ImgFrame::Type;
    const auto colormap = GENERATE(dai::Colormap::JET, dai::Colormap::TURBO);
    CAPTURE(colormap);

    const bool nv12 = outputType == Type::NV12;
    cv::Mat gray((height + 1) / 2, (width + 1) / 2, CV_8UC1);
    cv::randu(gray, 0, 256);
    cv::resize(gray, gray, {}, 2, 2, cv::INTER_NEAREST);  // Blocks of 2x2 equal pixels: NV12 keeps their color
    gray = gray(cv::Rect(0, 0, width, height)).clone();
    cv::Mat expected;
    cv::applyColorMap(gray, expected, colormap == dai::Colormap::TURBO ? cv::COLORMAP_TURBO : cv::COLORMAP_JET);
    if(nv12) expected = expected(cv::Rect(0, 0, width / 2 * 2, height / 2 * 2)).clone();

    dai::Pipeline pipeline(false);
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setRunOnHost(true);
    manip->initialConfig->setColormap(colormap);
    if(outputType != Type::NONE) manip->initialConfig->setFrameType(outputType);
    auto input = manip->inputImage.createInputQueue();
    auto output = manip->out.createOutputQueue();
    pipeline.start();

    // The first frame builds the operations, the next ones reuse them
    for(int i = 0; i < 3; ++i) {
        CAPTURE(i);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(gray, Type::GRAY8);
        frame->setSequenceNum(i);
        input->send(frame);
        bool timedOut = false;
        auto result = output->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(result != nullptr);
        REQUIRE(result->getType() == (outputType == Type::NONE ? Type::RGB888i : outputType));
        REQUIRE(static_cast<int>(result->getWidth()) == expected.cols);
        REQUIRE(static_cast<int>(result->getHeight()) == expected.rows);
        REQUIRE(cv::norm(result->getCvFrame(), expected, cv::NORM_INF) <= (nv12 ? 4 : 0));
    }
    pipeline.stop();
}

// The reference is the same transform without a colormap: cv::resize does not match the ImageManip interpolation
void checkColormapAfterTransform(dai::ImageManipConfig::ResizeMode mode, int outputWidth, int outputHeight) {
    using Type = dai::ImgFrame::Type;
    cv::Mat gray(400, 640, CV_8UC1);
    cv::randu(gray, 0, 256);

    dai::Pipeline pipeline(false);
    auto transform = pipeline.create<dai::node::ImageManip>();
    transform->setRunOnHost(true);
    transform->initialConfig->setOutputSize(outputWidth, outputHeight, mode);
    auto colormap = pipeline.create<dai::node::ImageManip>();
    colormap->setRunOnHost(true);
    colormap->initialConfig->setOutputSize(outputWidth, outputHeight, mode);
    colormap->initialConfig->setColormap(dai::Colormap::JET);
    auto transformInput = transform->inputImage.createInputQueue();
    auto colormapInput = colormap->inputImage.createInputQueue();
    auto transformOutput = transform->out.createOutputQueue();
    auto colormapOutput = colormap->out.createOutputQueue();
    pipeline.start();

    for(int i = 0; i < 3; ++i) {
        CAPTURE(i);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(gray, Type::GRAY8);
        frame->setSequenceNum(i);
        transformInput->send(frame);
        colormapInput->send(frame);
        bool timedOut = false;
        auto transformed = transformOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        auto result = colormapOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(transformed != nullptr);
        REQUIRE(result != nullptr);
        REQUIRE(transformed->getType() == Type::GRAY8);
        REQUIRE(transformed->getWidth() == outputWidth);
        REQUIRE(transformed->getHeight() == outputHeight);
        REQUIRE(result->getType() == Type::RGB888i);
        REQUIRE(result->getWidth() == outputWidth);
        REQUIRE(result->getHeight() == outputHeight);
        cv::Mat expected;
        cv::applyColorMap(transformed->getCvFrame(), expected, cv::COLORMAP_JET);
        cv::cvtColor(expected, expected, cv::COLOR_BGR2RGB);
        const cv::Mat rgb(outputHeight, outputWidth, CV_8UC3, result->getData().data(), result->getStride());
        REQUIRE(cv::norm(rgb, expected, cv::NORM_INF) == 0);
    }
    pipeline.stop();
}

// The reference converts the RGB888i colormap picture with a second ImageManip
void checkColormapConverted(dai::ImgFrame::Type outputType, bool resize) {
    cv::Mat gray(400, 640, CV_8UC1);
    cv::randu(gray, 0, 256);

    dai::Pipeline pipeline(false);
    auto oneStep = pipeline.create<dai::node::ImageManip>();
    auto colormap = pipeline.create<dai::node::ImageManip>();
    auto convert = pipeline.create<dai::node::ImageManip>();
    for(const auto& manip : {oneStep, colormap, convert}) manip->setRunOnHost(true);
    for(const auto& manip : {oneStep, colormap}) {
        manip->initialConfig->setColormap(dai::Colormap::TURBO);
        if(resize) manip->initialConfig->setOutputSize(512, 288, dai::ImageManipConfig::ResizeMode::CENTER_CROP);
    }
    for(const auto& manip : {oneStep, convert}) manip->initialConfig->setFrameType(outputType);
    colormap->out.link(convert->inputImage);
    auto oneStepInput = oneStep->inputImage.createInputQueue();
    auto colormapInput = colormap->inputImage.createInputQueue();
    auto oneStepOutput = oneStep->out.createOutputQueue();
    auto convertOutput = convert->out.createOutputQueue();
    pipeline.start();

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(gray, dai::ImgFrame::Type::GRAY8);
    oneStepInput->send(frame);
    colormapInput->send(frame);
    bool timedOut = false;
    auto result = oneStepOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    REQUIRE_FALSE(timedOut);
    auto expected = convertOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(result->getType() == outputType);
    REQUIRE(cv::norm(result->getCvFrame(), expected->getCvFrame(), cv::NORM_INF) == 0);
    pipeline.stop();
}

}  // namespace

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame to the default output type", "[ImageManip][Colormap]") {
    checkColormap(dai::ImgFrame::Type::NONE);
}

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame to RGB888i", "[ImageManip][Colormap]") {
    checkColormap(dai::ImgFrame::Type::RGB888i);
}

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame to other output types", "[ImageManip][Colormap]") {
    checkColormap(GENERATE(dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::NV12));
}

TEST_CASE("Host ImageManip colormaps a GRAY8 frame with an odd size to an even NV12 frame", "[ImageManip][Colormap]") {
    checkColormap(dai::ImgFrame::Type::NV12, 641, 401);
}

TEST_CASE("Host ImageManip colormaps a centre crop of a non-square GRAY8 frame", "[ImageManip][Colormap]") {
    checkColormapAfterTransform(dai::ImageManipConfig::ResizeMode::NONE, 320, 200);
}

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame scaled to another aspect ratio", "[ImageManip][Colormap]") {
    checkColormapAfterTransform(dai::ImageManipConfig::ResizeMode::STRETCH, 480, 200);
}

TEST_CASE("Host ImageManip colormaps a GRAY8 frame to other output types", "[ImageManip][Colormap]") {
    using Type = dai::ImgFrame::Type;
    const auto outputType = GENERATE(Type::BGR888i, Type::RGB888p, Type::BGR888p, Type::NV12, Type::YUV420p, Type::GRAY8);
    const auto resize = GENERATE(false, true);
    CAPTURE(outputType, resize);
    checkColormapConverted(outputType, resize);
}
