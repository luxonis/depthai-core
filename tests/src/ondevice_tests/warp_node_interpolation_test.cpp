#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"

namespace {
constexpr int inWidth = 128, inHeight = 96, outWidth = 64, outHeight = 48, left = 8, top = 6;

std::shared_ptr<dai::node::Warp> cropWarp(dai::Pipeline& pipeline) {
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(outWidth, outHeight);
    warp->setMaxOutputFrameSize(outWidth * outHeight);
    warp->setWarpMesh(
        std::vector<std::pair<float, float>>{{left, top}, {left + outWidth - 1, top}, {left, top + outHeight - 1}, {left + outWidth - 1, top + outHeight - 1}},
        2,
        2);
    return warp;
}

std::shared_ptr<dai::ImgFrame> rampFrame(int width, int height) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::GRAY8);
    frame->setSize(width, height);
    frame->setStride(width);
    std::vector<uint8_t> data(static_cast<size_t>(width) * height);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) data[static_cast<size_t>(y) * width + x] = static_cast<uint8_t>(x / 2 + y);
    }
    frame->setData(std::move(data));
    return frame;
}

int maxCropError(const dai::ImgFrame& output, const dai::ImgFrame& input, int cropLeft, int cropTop) {
    const auto pixels = output.getData();
    const auto source = input.getData();
    int worst = 0;
    for(unsigned int y = 0; y < output.getHeight(); ++y) {
        for(unsigned int x = 0; x < output.getWidth(); ++x) {
            const int expected = source[(y + cropTop) * input.getStride() + x + cropLeft];
            worst = std::max(worst, std::abs(pixels[y * output.getStride() + x] - expected));
        }
    }
    return worst;
}
}  // namespace

TEST_CASE("Warp with the default interpolation outputs frames", "[warp]") {
    dai::Pipeline pipeline;
    auto warp = cropWarp(pipeline);
    REQUIRE(warp->getInterpolation() == dai::Interpolation::AUTO);
    auto input = warp->inputImage.createInputQueue();
    auto output = warp->out.createOutputQueue();
    pipeline.start();

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::GRAY8);
    frame->setSize(inWidth, inHeight);
    frame->setStride(inWidth);
    frame->setData(std::vector<uint8_t>(inWidth * inHeight, 128));
    input->send(frame);

    bool timedOut = false;
    auto warped = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(warped->getWidth() == outWidth);
    REQUIRE(warped->getHeight() == outHeight);
    pipeline.stop();
}

TEST_CASE("RVC4 Warp rejects nearest-neighbor interpolation at start", "[warp]") {
    // Waits up to 10 s without connecting: an RVC2 is still rebooting after the previous test closed it
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("Only RVC4 has no nearest-neighbor Warp");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto warp = cropWarp(pipeline);
    warp->setInterpolation(dai::Interpolation::NEAREST_NEIGHBOR);
    warp->out.createOutputQueue();
    REQUIRE_THROWS_WITH(pipeline.start(), Catch::Matchers::ContainsSubstring("NEAREST_NEIGHBOR (2) is not supported on RVC4"));
}

TEST_CASE("RVC4 Warp follows changes of the input size, type and stride; YUV inputs give the Y plane", "[warp]") {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("RVC4-only test");
    constexpr int rowAlignedWidth = 128;
    constexpr int height = 40;
    constexpr float right = left + rowAlignedWidth - 1;
    constexpr float bottom = top + height - 1;
    constexpr float middleX = (left + right) / 2;
    constexpr float middleY = (top + bottom) / 2;
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(rowAlignedWidth, height);
    warp->setMaxOutputFrameSize(rowAlignedWidth * height);
    warp->setWarpMesh(std::vector<dai::Point2f>{{left, top},
                                                {middleX, top},
                                                {right, top},
                                                {left, middleY},
                                                {middleX, middleY},
                                                {right, middleY},
                                                {left, bottom},
                                                {middleX, bottom},
                                                {right, bottom}},
                      3,
                      3);
    auto input = warp->inputImage.createInputQueue();
    auto output = warp->out.createOutputQueue();
    pipeline.start();

    const auto variant = [](int width, int height, int stride, dai::ImgFrame::Type type, uint8_t brightness) {
        const auto ramp = rampFrame(width, height);
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(type);
        frame->setSize(width, height);
        frame->setStride(stride);
        const size_t lumaSize = static_cast<size_t>(stride) * height;
        const bool yuv = type == dai::ImgFrame::Type::NV12 || type == dai::ImgFrame::Type::YUV420p;
        std::vector<uint8_t> data(yuv ? lumaSize * 3 / 2 : lumaSize, 128);
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) data[static_cast<size_t>(y) * stride + x] = ramp->getData()[static_cast<size_t>(y) * width + x] / 2 + brightness;
        }
        if(yuv) {
            frame->fb.p2Offset = lumaSize;
            frame->fb.p3Offset = type == dai::ImgFrame::Type::YUV420p ? lumaSize * 5 / 4 : 0;
        }
        frame->setData(std::move(data));
        return frame;
    };
    const std::vector<std::shared_ptr<dai::ImgFrame>> frames = {variant(256, 128, 256, dai::ImgFrame::Type::GRAY8, 0),
                                                                variant(192, 64, 192, dai::ImgFrame::Type::GRAY8, 100),
                                                                variant(256, 128, 256, dai::ImgFrame::Type::RAW8, 50),
                                                                variant(192, 64, 192, dai::ImgFrame::Type::RAW8, 120),
                                                                variant(192, 64, 200, dai::ImgFrame::Type::RAW8, 30),
                                                                variant(256, 64, 264, dai::ImgFrame::Type::GRAY8, 80),
                                                                variant(256, 128, 256, dai::ImgFrame::Type::NV12, 20),
                                                                variant(192, 64, 192, dai::ImgFrame::Type::YUV420p, 60),
                                                                variant(256, 128, 256, dai::ImgFrame::Type::GRAY8, 10)};
    for(const auto& frame : frames) {
        CAPTURE(frame->getWidth(), frame->getHeight(), frame->getStride(), frame->getType());
        input->send(frame);
        bool timedOut = false;
        const auto warped = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(warped->getType() == (frame->getType() == dai::ImgFrame::Type::RAW8 ? dai::ImgFrame::Type::RAW8 : dai::ImgFrame::Type::GRAY8));
        REQUIRE(warped->getWidth() == rowAlignedWidth);
        REQUIRE(warped->getHeight() == height);
        REQUIRE(maxCropError(*warped, *frame, left, top) <= 2);
    }
}

TEST_CASE("RVC4 Warp output size 0 follows the input size", "[warp]") {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("RVC4-only test");
    constexpr int width = 256;
    constexpr int height = 128;
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(0, 0);
    warp->setMaxOutputFrameSize(width * height);
    warp->setWarpMesh(std::vector<dai::Point2f>{{0, 0},
                                                {(width - 1) / 2.0f, 0},
                                                {width - 1, 0},
                                                {0, (height - 1) / 2.0f},
                                                {(width - 1) / 2.0f, (height - 1) / 2.0f},
                                                {width - 1, (height - 1) / 2.0f},
                                                {0, height - 1},
                                                {(width - 1) / 2.0f, height - 1},
                                                {width - 1, height - 1}},
                      3,
                      3);
    auto input = warp->inputImage.createInputQueue();
    auto output = warp->out.createOutputQueue();
    pipeline.start();

    const auto frame = rampFrame(width, height);
    input->send(frame);
    bool timedOut = false;
    const auto warped = output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(warped->getWidth() == width);
    REQUIRE(warped->getHeight() == height);
    REQUIRE(maxCropError(*warped, *frame, 0, 0) <= 2);
}

TEST_CASE("RVC4 Warp stops with an error for a frame or a mesh that it cannot use", "[warp]") {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("RVC4-only test");
    struct Case {
        std::string expected;
        bool withMesh;
        dai::ImgFrame::Type type;
        size_t dataSize;
    };
    const auto testCase = GENERATE(Case{"is not supported on RVC4", true, dai::ImgFrame::Type::RAW16, static_cast<size_t>(inWidth) * inHeight * 2},
                                   Case{"RVC4 needs a warp mesh", false, dai::ImgFrame::Type::GRAY8, static_cast<size_t>(inWidth) * inHeight},
                                   Case{"has less data than its size", true, dai::ImgFrame::Type::RAW8, static_cast<size_t>(inWidth) * (inHeight / 2)});
    const auto& expected = testCase.expected;
    CAPTURE(expected);
    std::mutex mutex;
    std::vector<std::string> errors;
    auto device = std::make_shared<dai::Device>(info);
    device->addLogCallback([&](const dai::LogMessage& message) {
        std::lock_guard<std::mutex> lock(mutex);
        if(message.level >= dai::LogLevel::ERR) errors.push_back(message.payload);
    });
    dai::Pipeline pipeline(device);
    auto warp = testCase.withMesh ? cropWarp(pipeline) : pipeline.create<dai::node::Warp>();
    warp->setOutputSize(outWidth, outHeight);
    auto input = warp->inputImage.createInputQueue();
    auto output = warp->out.createOutputQueue();
    pipeline.start();

    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(testCase.type);
    frame->setSize(inWidth, inHeight);
    frame->setStride(inWidth * frame->getBytesPerPixel());
    frame->setData(std::vector<uint8_t>(testCase.dataSize, 128));
    input->send(frame);

    bool timedOut = false;
    REQUIRE_THROWS_AS(output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut), dai::MessageQueue::QueueException);
    const auto logged = [&]() {
        std::lock_guard<std::mutex> lock(mutex);
        return std::any_of(errors.begin(), errors.end(), [&](const std::string& error) { return error.find(expected) != std::string::npos; });
    };
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while(!logged() && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    CAPTURE(errors);
    REQUIRE(logged());
}

TEST_CASE("RVC4 Warp keeps a resized GRAY8 camera output running", "[warp]") {
    auto [found, info] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    if(info.platform != X_LINK_RVC4) SKIP("RVC4-only test");
    dai::Pipeline pipeline(std::make_shared<dai::Device>(info));
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(640, 480);
    warp->setMaxOutputFrameSize(640 * 480);
    warp->setWarpMesh(std::vector<std::pair<float, float>>{{0, 0}, {639, 0}, {0, 479}, {639, 479}}, 2, 2);
    camera->requestOutput({640, 480}, dai::ImgFrame::Type::GRAY8)->link(warp->inputImage);
    auto output = warp->out.createOutputQueue();
    pipeline.start();
    constexpr int moreFramesThanTheCameraPool = 30;
    for(int i = 0; i < moreFramesThanTheCameraPool; ++i) {
        bool timedOut = false;
        REQUIRE(output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut) != nullptr);
        REQUIRE_FALSE(timedOut);
    }
}
