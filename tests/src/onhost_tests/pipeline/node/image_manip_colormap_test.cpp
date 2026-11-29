#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"

namespace {

void checkColormap(dai::ImgFrame::Type outputType) {
    using Type = dai::ImgFrame::Type;
    const auto colormap = GENERATE(dai::Colormap::JET, dai::Colormap::TURBO);
    CAPTURE(colormap);

    constexpr int width = 640;
    constexpr int height = 400;
    cv::Mat gray(height, width, CV_8UC1);
    cv::randu(gray, 0, 256);
    cv::Mat expected;
    cv::applyColorMap(gray, expected, colormap == dai::Colormap::TURBO ? cv::COLORMAP_TURBO : cv::COLORMAP_JET);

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
        REQUIRE(result->getType() == Type::RGB888i);
        REQUIRE(result->getWidth() == width);
        REQUIRE(result->getHeight() == height);
        REQUIRE(cv::norm(result->getCvFrame(), expected, cv::NORM_INF) == 0);
    }
    pipeline.stop();
}

}  // namespace

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame to the default output type", "[ImageManip][Colormap]") {
    checkColormap(dai::ImgFrame::Type::NONE);
}

TEST_CASE("Host ImageManip colormaps a non-square GRAY8 frame to RGB888i", "[ImageManip][Colormap]") {
    checkColormap(dai::ImgFrame::Type::RGB888i);
}

TEST_CASE("Host ImageManip colormaps a resized non-square GRAY8 frame", "[ImageManip][Colormap]") {
    using Type = dai::ImgFrame::Type;
    constexpr int outputWidth = 320;
    constexpr int outputHeight = 200;
    cv::Mat gray(400, 640, CV_8UC1);
    cv::randu(gray, 0, 256);

    dai::Pipeline pipeline(false);
    auto resize = pipeline.create<dai::node::ImageManip>();
    resize->setRunOnHost(true);
    resize->initialConfig->setOutputSize(outputWidth, outputHeight);
    auto colormap = pipeline.create<dai::node::ImageManip>();
    colormap->setRunOnHost(true);
    colormap->initialConfig->setOutputSize(outputWidth, outputHeight);
    colormap->initialConfig->setColormap(dai::Colormap::JET);
    auto resizeInput = resize->inputImage.createInputQueue();
    auto colormapInput = colormap->inputImage.createInputQueue();
    auto resizeOutput = resize->out.createOutputQueue();
    auto colormapOutput = colormap->out.createOutputQueue();
    pipeline.start();

    for(int i = 0; i < 3; ++i) {
        CAPTURE(i);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(gray, Type::GRAY8);
        frame->setSequenceNum(i);
        resizeInput->send(frame);
        colormapInput->send(frame);
        bool timedOut = false;
        auto resized = resizeOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        auto result = colormapOutput->get<dai::ImgFrame>(std::chrono::seconds(3), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(resized != nullptr);
        REQUIRE(result != nullptr);
        REQUIRE(resized->getType() == Type::GRAY8);
        REQUIRE(result->getType() == Type::RGB888i);
        REQUIRE(result->getWidth() == outputWidth);
        REQUIRE(result->getHeight() == outputHeight);
        cv::Mat expected;
        cv::applyColorMap(resized->getCvFrame(), expected, cv::COLORMAP_JET);
        REQUIRE(cv::norm(result->getCvFrame(), expected, cv::NORM_INF) == 0);
    }
    pipeline.stop();
}
