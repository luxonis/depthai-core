#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"

namespace {
using Type = dai::ImgFrame::Type;
using Config = dai::ImageManipConfig;

std::shared_ptr<dai::ImgFrame> picture(std::mt19937& random, Type type, unsigned w, unsigned h, unsigned padding, float k1) {
    const auto pad = [&] { return 2 * static_cast<unsigned>(random() % (padding + 1)); };
    const unsigned bytes = type == Type::RGB888i || type == Type::BGR888i ? 3 : 1;
    auto f = std::make_shared<dai::ImgFrame>();
    f->setType(type).setSize(w, h);
    const unsigned stride = w * bytes + pad();
    f->setStride(stride);
    f->fb.p1Offset = pad();
    f->fb.p2Offset = f->fb.p1Offset + stride * h + pad();
    if(type == Type::NV12) {
        f->fb.p3Offset = f->fb.p2Offset;
    } else {
        f->fb.p3Offset = f->fb.p2Offset + (type == Type::YUV420p ? stride / 2 * (h / 2) : stride * h + pad());
    }
    std::vector<uint8_t> data(f->fb.p3Offset + stride * h);
    for(auto& b : data) b = static_cast<uint8_t>(random());
    f->setData(data);
    std::vector<float> distortion;
    if(k1 != 0) distortion = {k1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    const auto fx = 0.8F * static_cast<float>(w);
    f->transformation = dai::ImgTransformation(
        w, h, {{{fx, 0, static_cast<float>(w) / 2}, {0, fx, static_cast<float>(h) / 2}, {0, 0, 1}}}, dai::CameraModel::Perspective, distortion);
    return f;
}

struct Step {
    std::string name;
    std::function<void(Config&)> change;
    Type type;
    unsigned padding;
    float k1;
};

std::vector<uint8_t> pixels(dai::ImgFrame& f) {
    const auto type = f.getType();
    const size_t w = f.getWidth();
    const size_t h = f.getHeight();
    const size_t stride = f.getStride();
    struct Plane {
        size_t offset, stride, rowBytes, rows;
    };
    std::vector<Plane> planes{{f.fb.p1Offset, stride, type == Type::RGB888i || type == Type::BGR888i ? 3 * w : w, h}};
    if(type == Type::NV12) planes.push_back({f.fb.p2Offset, stride, w, h / 2});
    if(type == Type::YUV420p) {
        planes.push_back({f.fb.p2Offset, stride / 2, w / 2, h / 2});
        planes.push_back({f.fb.p3Offset, stride / 2, w / 2, h / 2});
    }
    if(type == Type::RGB888p || type == Type::BGR888p) {
        planes.push_back({f.fb.p2Offset, stride, w, h});
        planes.push_back({f.fb.p3Offset, stride, w, h});
    }
    const auto data = f.getData();
    std::vector<uint8_t> result;
    for(const auto& p : planes) {
        for(size_t y = 0; y < p.rows; ++y) {
            auto* const row = data.data() + p.offset + y * p.stride;
            result.insert(result.end(), row, row + p.rowBytes);
        }
    }
    return result;
}

std::shared_ptr<dai::ImgFrame> receive(dai::MessageQueue& queue) {
    bool timedOut = false;
    auto frame = queue.get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}
}  // namespace

TEST_CASE("a running ImageManip on the device gives the output of a new one, while the configuration and the input layout change") {
    const std::vector<Step> steps{
        {"crop", [](Config& c) { c.addCrop(6, 4, 100, 60); }, Type::NV12, 0, 0},
        {"rotation", [](Config& c) { c.addRotateDeg(33); }, Type::GRAY8, 24, 0},
        {"undistortion", [](Config& c) { c.setUndistort(true); }, Type::NV12, 8, -0.2F},
        {"crop again", [](Config& c) { c.addCrop(6, 4, 100, 60); }, Type::NV12, 0, 0},
        {"letterbox", [](Config& c) { c.setOutputSize(90, 90, Config::ResizeMode::LETTERBOX).setBackgroundColor(200, 30, 90); }, Type::RGB888i, 12, 0},
        {"undistorted crop", [](Config& c) { c.addCrop(10, 8, 96, 64).setUndistort(true); }, Type::GRAY8, 0, -0.2F},
        {"colormap", [](Config& c) { c.setColormap(dai::Colormap::TURBO); }, Type::GRAY8, 16, 0},
        {"frame type", [](Config& c) { c.setFrameType(Type::BGR888p); }, Type::YUV420p, 8, 0},
        {"flips", [](Config& c) { c.addFlipHorizontal().addFlipVertical(); }, Type::BGR888p, 4, 0},
        {"rotation again", [](Config& c) { c.addRotateDeg(33); }, Type::GRAY8, 24, 0},
    };
    std::mt19937 random(7);
    std::vector<std::shared_ptr<dai::ImgFrame>> frames;
    frames.reserve(steps.size());
    for(const auto& step : steps) frames.push_back(picture(random, step.type, 128, 96, step.padding, step.k1));

    dai::Pipeline pipeline;
    auto running = pipeline.create<dai::node::ImageManip>();
    running->inputConfig.setWaitForMessage(true);
    running->setMaxOutputFrameSize(1024 * 1024);
    auto runningImages = running->inputImage.createInputQueue();
    auto runningConfigs = running->inputConfig.createInputQueue();
    auto runningOutput = running->out.createOutputQueue();
    std::vector<std::shared_ptr<dai::InputQueue>> freshImages;
    std::vector<std::shared_ptr<dai::MessageQueue>> freshOutputs;
    for(const auto& step : steps) {
        auto fresh = pipeline.create<dai::node::ImageManip>();
        step.change(*fresh->initialConfig);
        fresh->setMaxOutputFrameSize(1024 * 1024);
        freshImages.push_back(fresh->inputImage.createInputQueue());
        freshOutputs.push_back(fresh->out.createOutputQueue());
    }
    pipeline.start();
    for(size_t i = 0; i < steps.size(); ++i) {
        auto config = std::make_shared<Config>();
        steps[i].change(*config);
        runningConfigs->send(config);
        runningImages->send(frames[i]);
        freshImages[i]->send(frames[i]);
        const auto got = receive(*runningOutput);
        const auto want = receive(*freshOutputs[i]);
        CAPTURE(i, steps[i].name);
        REQUIRE(got->getType() == want->getType());
        REQUIRE(got->getWidth() == want->getWidth());
        REQUIRE(got->getHeight() == want->getHeight());
        REQUIRE(got->getStride() == want->getStride());
        CHECK(pixels(*got) == pixels(*want));
        CHECK(got->transformation.isEqualTransformation(want->transformation));
        CHECK(got->transformation.getDistortionCoefficients() == want->transformation.getDistortionCoefficients());
    }
}
