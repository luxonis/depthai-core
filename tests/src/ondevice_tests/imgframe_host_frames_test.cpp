#include <catch2/catch_all.hpp>
#include <opencv2/opencv.hpp>

#include "depthai/depthai.hpp"

namespace {
using Type = dai::ImgFrame::Type;
constexpr int WIDTH = 640, HEIGHT = 480;

// Smooth, so that chroma subsampling loses little, and different in every channel.
cv::Mat sourceImage() {
    cv::Mat image(HEIGHT, WIDTH, CV_8UC3);
    for(int y = 0; y < HEIGHT; ++y)
        for(int x = 0; x < WIDTH; ++x)
            image.at<cv::Vec3b>(y, x) = cv::Vec3b(32 + x * 192 / WIDTH, 32 + y * 192 / HEIGHT, 32 + (x + y) * 192 / (WIDTH + HEIGHT));
    return image;
}

struct Manip {
    dai::Pipeline pipeline;
    std::shared_ptr<dai::InputQueue> images, configs;
    std::shared_ptr<dai::MessageQueue> out;
    Manip() {
        auto manip = pipeline.create<dai::node::ImageManip>();
        manip->setMaxOutputFrameSize(WIDTH * HEIGHT * 3);
        manip->inputConfig.setWaitForMessage(true);
        images = manip->inputImage.createInputQueue();
        configs = manip->inputConfig.createInputQueue();
        out = manip->out.createOutputQueue();
        pipeline.start();
    }
    std::shared_ptr<dai::ImgFrame> run(const std::shared_ptr<dai::ImgFrame>& frame, Type outputType) {
        auto config = std::make_shared<dai::ImageManipConfig>();
        config->setFrameType(outputType);
        configs->send(config);
        images->send(frame);
        bool timedOut = false;
        auto output = out->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        if(timedOut) FAIL("No ImageManip output for input type " << static_cast<int>(frame->getType()));
        REQUIRE(output->getType() == outputType);
        REQUIRE(output->getWidth() == WIDTH);
        REQUIRE(output->getHeight() == HEIGHT);
        return output;
    }
};
}  // namespace

// NV21 is not covered: neither RVC2 nor RVC4 ImageManip accepts it.
TEST_CASE("Frames built with setCvFrame are read correctly by a device node", "[imgframe][setcvframe]") {
    const cv::Mat source = sourceImage();
    cv::Mat gray;
    cv::cvtColor(source, gray, cv::COLOR_BGR2GRAY);
    Manip manip;
    // RVC2 warps even an identity transform: it writes wrong values into the outer pixels and
    // rounds by up to 1 (up to 4 in interpolated chroma).
    const bool rvc2 = manip.pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2;
    const int border = rvc2 ? 4 : 0;
    const cv::Rect interior(border, border, WIDTH - 2 * border, HEIGHT - 2 * border);

    // Each encoding of one picture must give the same BGR on the device as on the host.
    std::map<Type, cv::Mat> deviceBgr;
    for(const auto type : {Type::BGR888i, Type::RGB888i, Type::BGR888p, Type::RGB888p, Type::NV12, Type::YUV420p, Type::GRAY8}) {
        CAPTURE(static_cast<int>(type));
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setCvFrame(type == Type::GRAY8 ? gray : source, type);
        const cv::Mat hostDecoded = frame->getCvFrame();

        // An identity config keeps the type, so a wrong plane layout shows up as different pixels.
        const cv::Mat identity = manip.run(frame, type)->getCvFrame();
        REQUIRE(identity.type() == hostDecoded.type());
        const bool yuv = type == Type::NV12 || type == Type::YUV420p;
        CHECK(cv::norm(identity(interior), hostDecoded(interior), cv::NORM_INF) <= (yuv && rvc2 ? 4 : 1));

        deviceBgr[type] = manip.run(frame, Type::BGR888i)->getCvFrame()(interior);
    }
    for(const auto type : {Type::RGB888i, Type::BGR888p, Type::RGB888p}) {
        CAPTURE(static_cast<int>(type));
        CHECK(cv::norm(deviceBgr[type], source(interior), cv::NORM_INF) <= 1);
        CHECK(cv::norm(deviceBgr[type], deviceBgr[Type::BGR888i], cv::NORM_INF) == 0);
    }
    CHECK(cv::norm(deviceBgr[Type::YUV420p], deviceBgr[Type::NV12], cv::NORM_INF) <= 1);
    // The device color matrix may differ from OpenCV's, so only reject gross errors such as swapped chroma.
    CHECK(cv::norm(deviceBgr[Type::NV12], source(interior), cv::NORM_L1) / deviceBgr[Type::NV12].total() / 3 <= 12);
    cv::Mat grayBgr;
    cv::cvtColor(gray(interior), grayBgr, cv::COLOR_GRAY2BGR);
    CHECK(cv::norm(deviceBgr[Type::GRAY8], grayBgr, cv::NORM_INF) <= 1);
}

TEST_CASE("getFrameShared keeps a received frame valid after the message and queue are gone", "[imgframe][getframeshared]") {
    cv::Mat view, expected;
    std::weak_ptr<dai::Memory> memory;
    {
        Manip manip;
        auto input = std::make_shared<dai::ImgFrame>();
        input->setCvFrame(sourceImage(), Type::BGR888i);
        auto output = manip.run(input, Type::BGR888i);
        view = output->getFrameShared();
        REQUIRE(view.data == output->getData().data());  // a view, not a copy
        expected = view.clone();
        memory = output->data;
        manip.pipeline.stop();
    }
    REQUIRE_FALSE(memory.expired());
    CHECK(cv::norm(view, expected, cv::NORM_INF) == 0);
    view.release();
    CHECK(memory.expired());
}
