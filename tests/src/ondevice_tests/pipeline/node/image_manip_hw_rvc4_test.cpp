#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"

namespace {
using Type = dai::ImgFrame::Type;
constexpr uint32_t WIDTH = 1920;
constexpr uint32_t HEIGHT = 1080;

double rampY(double x, double y) {
    return 20 + 100 * x / WIDTH + 100 * y / HEIGHT;
}
double rampU(double x) {
    return 60 + 120 * x / WIDTH;
}
double rampV(double y) {
    return 60 + 120 * y / HEIGHT;
}

std::shared_ptr<dai::ImgFrame> ramp(Type type) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type).setSize(WIDTH, HEIGHT);
    frame->fb.stride = WIDTH;
    frame->fb.p2Offset = WIDTH * HEIGHT;
    frame->fb.p3Offset = WIDTH * HEIGHT * 5 / 4;
    std::vector<uint8_t> data(type == Type::GRAY8 ? WIDTH * HEIGHT : WIDTH * HEIGHT * 3 / 2);
    for(uint32_t y = 0; y < HEIGHT; ++y) {
        for(uint32_t x = 0; x < WIDTH; ++x) data[y * WIDTH + x] = static_cast<uint8_t>(std::lround(rampY(x, y)));
    }
    for(uint32_t y = 0; type != Type::GRAY8 && y < HEIGHT / 2; ++y) {
        for(uint32_t x = 0; x < WIDTH / 2; ++x) {
            const auto u = static_cast<uint8_t>(std::lround(rampU(2 * x)));
            const auto v = static_cast<uint8_t>(std::lround(rampV(2 * y)));
            if(type == Type::NV12) {
                data[frame->fb.p2Offset + y * WIDTH + 2 * x] = u;
                data[frame->fb.p2Offset + y * WIDTH + 2 * x + 1] = v;
            } else {
                data[frame->fb.p2Offset + y * WIDTH / 2 + x] = u;
                data[frame->fb.p3Offset + y * WIDTH / 2 + x] = v;
            }
        }
    }
    frame->setData(data);
    frame->transformation = dai::ImgTransformation(WIDTH, HEIGHT);
    return frame;
}

struct Job {
    uint32_t x, y, width, height, outWidth, outHeight;
};

double largestRampError(dai::ImgFrame& out, const Job& job) {
    const auto data = out.getData();
    const int w = static_cast<int>(out.getWidth());
    const int h = static_cast<int>(out.getHeight());
    const double sx = static_cast<double>(job.width) / w;
    const double sy = static_cast<double>(job.height) / h;
    const double x0 = job.x;
    const double y0 = job.y;
    double worst = 0;
    for(int y = 2; y < h - 2; ++y) {
        for(int x = 2; x < w - 2; ++x) {
            const double expected = rampY(x0 + (x + 0.5) * sx - 0.5, y0 + (y + 0.5) * sy - 0.5);
            worst = std::max(worst, std::abs(data[out.fb.p1Offset + y * out.getStride() + x] - expected));
        }
    }
    if(out.getType() == Type::GRAY8) return worst;
    const bool nv12 = out.getType() == Type::NV12;
    const size_t chromaStride = nv12 ? out.getStride() : out.getStride() / 2;
    for(int y = 2; y < h / 2 - 2; ++y) {
        for(int x = 2; x < w / 2 - 2; ++x) {
            const size_t u = out.fb.p2Offset + y * chromaStride + (nv12 ? 2 * x : x);
            const size_t v = nv12 ? u + 1 : out.fb.p3Offset + y * chromaStride + x;
            worst = std::max({worst, std::abs(data[u] - rampU(x0 + (2 * x + 1) * sx - 1)), std::abs(data[v] - rampV(y0 + (2 * y + 1) * sy - 1))});
        }
    }
    return worst;
}
}  // namespace

TEST_CASE("ImageManip with the hardware backend downscales and crops NV12, GRAY8 and YUV420p frames") {
    const auto type = GENERATE(Type::NV12, Type::GRAY8, Type::YUV420p);
    CAPTURE(type);
    dai::Pipeline pipeline;
    auto manip = pipeline.create<dai::node::ImageManip>();
    manip->setBackend(dai::ImageManipProperties::Backend::HW);
    manip->setMaxOutputFrameSize(static_cast<int>(WIDTH * HEIGHT * 2));
    manip->inputConfig.setWaitForMessage(true);
    auto input = manip->inputImage.createInputQueue();
    auto configs = manip->inputConfig.createInputQueue();
    auto output = manip->out.createOutputQueue();
    pipeline.start();
    const auto frame = ramp(type);
    for(const auto& job : {Job{0, 0, WIDTH, HEIGHT, 960, 540}, Job{320, 180, 1280, 720, 640, 360}, Job{200, 100, 1000, 600, 300, 300}}) {
        auto config = std::make_shared<dai::ImageManipConfig>();
        if(job.width != WIDTH) config->addCrop(job.x, job.y, job.width, job.height);
        config->setOutputSize(job.outWidth, job.outHeight, dai::ImageManipConfig::ResizeMode::STRETCH);
        configs->send(config);
        input->send(frame);
        bool timedOut = false;
        const auto out = output->get<dai::ImgFrame>(std::chrono::seconds(10), timedOut);
        REQUIRE(out != nullptr);
        CAPTURE(job.x, job.y, job.width, job.height);
        REQUIRE(out->getType() == type);
        REQUIRE(out->getWidth() == job.outWidth);
        REQUIRE(out->getHeight() == job.outHeight);
        CHECK(largestRampError(*out, job) <= 2);
    }
}
