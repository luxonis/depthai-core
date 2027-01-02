#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

namespace {
using Type = dai::ImgFrame::Type;
constexpr int inWidth = 256;
constexpr int inHeight = 128;

struct Source {
    double x;
    double y;
};
using Mapping = std::function<Source(double, double)>;

std::shared_ptr<dai::Device> anyDevice() {
    auto [found, info] = dai::Device::getAnyAvailableDevice(std::chrono::seconds(30));
    REQUIRE(found);
    return std::make_shared<dai::Device>(info);
}

std::shared_ptr<dai::ImgFrame> grayFrame(int width, int height, Type type, int64_t sequence, const std::function<uint8_t(int, int)>& pixel) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(width, height);
    frame->setStride(width);
    frame->setSequenceNum(sequence);
    frame->setTimestamp(std::chrono::steady_clock::now());
    std::vector<uint8_t> data(static_cast<size_t>(width) * height);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) data[static_cast<size_t>(y) * width + x] = pixel(x, y);
    }
    frame->setData(std::move(data));
    return frame;
}

std::shared_ptr<dai::ImgFrame> smoothFrame(int64_t sequence, int phase = 0) {
    return grayFrame(inWidth, inHeight, Type::GRAY8, sequence, [phase](int x, int y) {
        return static_cast<uint8_t>(std::lround(100 + 0.3 * x + 0.4 * y + 25 * std::sin((x + phase) / 23.0) * std::cos(y / 17.0)));
    });
}

double bilinear(const dai::ImgFrame& frame, double x, double y) {
    const auto data = frame.getData();
    const int left = std::clamp(static_cast<int>(std::floor(x)), 0, static_cast<int>(frame.getWidth()) - 2);
    const int top = std::clamp(static_cast<int>(std::floor(y)), 0, static_cast<int>(frame.getHeight()) - 2);
    const double fx = x - left;
    const double fy = y - top;
    const auto at = [&](int row, int col) { return static_cast<double>(data[static_cast<size_t>(row) * frame.getStride() + col]); };
    return (1 - fy) * ((1 - fx) * at(top, left) + fx * at(top, left + 1)) + fy * ((1 - fx) * at(top + 1, left) + fx * at(top + 1, left + 1));
}

struct Law {
    std::string name;
    int outWidth;
    int outHeight;
    int meshWidth;
    int meshHeight;
    Mapping mapping;
};

std::vector<dai::Point2f> meshOf(const Law& law) {
    std::vector<dai::Point2f> points;
    for(int row = 0; row < law.meshHeight; ++row) {
        for(int col = 0; col < law.meshWidth; ++col) {
            const auto source = law.mapping(static_cast<double>(col) * (law.outWidth - 1) / (law.meshWidth - 1),
                                            static_cast<double>(row) * (law.outHeight - 1) / (law.meshHeight - 1));
            points.emplace_back(static_cast<float>(source.x), static_cast<float>(source.y));
        }
    }
    return points;
}

Source meshSource(const Law& law, const std::vector<dai::Point2f>& mesh, int x, int y) {
    const double u = static_cast<double>(x) * (law.meshWidth - 1) / (law.outWidth - 1);
    const double v = static_cast<double>(y) * (law.meshHeight - 1) / (law.outHeight - 1);
    const int col = std::min(static_cast<int>(u), law.meshWidth - 2);
    const int row = std::min(static_cast<int>(v), law.meshHeight - 2);
    const double fx = u - col;
    const double fy = v - row;
    const auto& p00 = mesh[row * law.meshWidth + col];
    const auto& p01 = mesh[row * law.meshWidth + col + 1];
    const auto& p10 = mesh[(row + 1) * law.meshWidth + col];
    const auto& p11 = mesh[(row + 1) * law.meshWidth + col + 1];
    return {(1 - fy) * ((1 - fx) * p00.x + fx * p01.x) + fy * ((1 - fx) * p10.x + fx * p11.x),
            (1 - fy) * ((1 - fx) * p00.y + fx * p01.y) + fy * ((1 - fx) * p10.y + fx * p11.y)};
}

struct Errors {
    double worst = 0;
    double mean = 0;
};

Errors compare(const dai::ImgFrame& output, const dai::ImgFrame& input, const Law& law, const std::vector<dai::Point2f>& mesh) {
    Errors errors;
    const auto pixels = output.getData();
    for(int y = 0; y < law.outHeight; ++y) {
        for(int x = 0; x < law.outWidth; ++x) {
            const auto source = meshSource(law, mesh, x, y);
            const double error = std::abs(pixels[static_cast<size_t>(y) * output.getStride() + x] - bilinear(input, source.x, source.y));
            errors.worst = std::max(errors.worst, error);
            errors.mean += error;
        }
    }
    errors.mean /= static_cast<double>(law.outWidth) * law.outHeight;
    return errors;
}

struct WarpQueues {
    std::shared_ptr<dai::InputQueue> input;
    std::shared_ptr<dai::MessageQueue> output;
};

WarpQueues createWarp(dai::Pipeline& pipeline, const Law& law, dai::Interpolation interpolation = dai::Interpolation::BILINEAR) {
    auto warp = pipeline.create<dai::node::Warp>();
    warp->setOutputSize(law.outWidth, law.outHeight);
    warp->setMaxOutputFrameSize(law.outWidth * law.outHeight);
    warp->setInterpolation(interpolation);
    warp->setWarpMesh(meshOf(law), law.meshWidth, law.meshHeight);
    return {warp->inputImage.createInputQueue(), warp->out.createOutputQueue()};
}

std::shared_ptr<dai::ImgFrame> warpFrame(const WarpQueues& queues, const std::shared_ptr<dai::ImgFrame>& frame) {
    queues.input->send(frame);
    bool timedOut = false;
    auto output = queues.output->get<dai::ImgFrame>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    return output;
}

std::vector<uint8_t> activePixels(const dai::ImgFrame& frame) {
    std::vector<uint8_t> pixels;
    const auto data = frame.getData();
    for(unsigned int y = 0; y < frame.getHeight(); ++y) {
        const auto* row = data.data() + static_cast<size_t>(y) * frame.getStride();
        pixels.insert(pixels.end(), row, row + frame.getWidth());
    }
    return pixels;
}

const std::vector<Law>& geometricLaws() {
    static const std::vector<Law> laws = {{"identity", inWidth, inHeight, 3, 3, [](double x, double y) { return Source{x, y}; }},
                                          {"translation", 128, 40, 3, 3, [](double x, double y) { return Source{x + 37, y + 29}; }},
                                          {"half scale", 128, 64, 3, 3, [](double x, double y) { return Source{2 * x + 0.5, 2 * y + 0.5}; }},
                                          {"mirror", 128, 128, 3, 3, [](double x, double y) { return Source{191 - x, y}; }},
                                          {"quarter turn", 128, 128, 5, 5, [](double x, double y) { return Source{191 - y, 0.5 + x * 126 / 127}; }},
                                          {"barrel", inWidth, inHeight, 17, 13, [](double x, double y) {
                                               const double dx = (x - 127.5) / 127.5;
                                               const double dy = (y - 63.5) / 127.5;
                                               const double scale = 0.88 + 0.08 * (dx * dx + dy * dy);
                                               return Source{127.5 + 127.5 * scale * dx, 63.5 + 127.5 * scale * dy};
                                           }}};
    return laws;
}
}  // namespace

TEST_CASE("Warp output equals an independent bilinear remap of the input for each mesh", "[warp]") {
    dai::Pipeline pipeline(anyDevice());
    const bool rvc4 = pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4;
    std::vector<WarpQueues> queues;
    for(const auto& law : geometricLaws()) queues.push_back(createWarp(pipeline, law));
    pipeline.start();

    const double worstError = rvc4 ? 4 : 1;
    const double meanError = rvc4 ? 0.75 : 0.35;
    for(size_t index = 0; index < geometricLaws().size(); ++index) {
        const auto& law = geometricLaws()[index];
        for(const auto type : {Type::GRAY8, Type::RAW8}) {
            CAPTURE(law.name, type);
            auto input = smoothFrame(static_cast<int64_t>(index));
            input->setType(type);
            const auto output = warpFrame(queues[index], input);
            REQUIRE(output->getType() == type);
            REQUIRE(output->getWidth() == static_cast<unsigned int>(law.outWidth));
            REQUIRE(output->getHeight() == static_cast<unsigned int>(law.outHeight));
            const auto errors = compare(*output, *input, law, meshOf(law));
            CAPTURE(errors.worst, errors.mean);
            REQUIRE(errors.worst <= worstError);
            REQUIRE(errors.mean <= meanError);
        }
    }
}

TEST_CASE("Warp outputs depend only on the current input and carry its sequence number and timestamp", "[warp]") {
    dai::Pipeline pipeline(anyDevice());
    const auto& law = geometricLaws()[5];
    auto queues = createWarp(pipeline, law);
    pipeline.start();

    const std::array<int, 5> phases = {0, 40, 0, 40, 0};
    std::vector<std::vector<uint8_t>> outputs;
    for(size_t index = 0; index < phases.size(); ++index) {
        CAPTURE(index);
        const auto input = smoothFrame(100 + static_cast<int64_t>(index), phases[index]);
        const auto output = warpFrame(queues, input);
        REQUIRE(output->getSequenceNum() == input->getSequenceNum());
        REQUIRE(output->getTimestamp() == input->getTimestamp());
        outputs.push_back(activePixels(*output));
    }
    REQUIRE(outputs[0] != outputs[1]);
    REQUIRE(outputs[2] == outputs[0]);
    REQUIRE(outputs[4] == outputs[0]);
    REQUIRE(outputs[3] == outputs[1]);
}

TEST_CASE("Warp BILINEAR stays between the neighbour pixels on an edge, BICUBIC overshoots it", "[warp]") {
    dai::Pipeline pipeline(anyDevice());
    const Law halfPixel{"half pixel shift", 128, 64, 3, 3, [](double x, double y) { return Source{x + 64.5, y + 32}; }};
    auto bilinearQueues = createWarp(pipeline, halfPixel, dai::Interpolation::BILINEAR);
    auto bicubicQueues = createWarp(pipeline, halfPixel, dai::Interpolation::BICUBIC);
    pipeline.start();

    constexpr uint8_t dark = 60;
    constexpr uint8_t bright = 190;
    constexpr int edge = 128;
    const auto input = grayFrame(inWidth, inHeight, Type::GRAY8, 1, [](int x, int) { return x < edge ? dark : bright; });
    const auto bilinearOutput = activePixels(*warpFrame(bilinearQueues, input));
    const auto bicubicOutput = activePixels(*warpFrame(bicubicQueues, input));

    int bicubicOvershoots = 0;
    for(int y = 0; y < halfPixel.outHeight; ++y) {
        for(int x = 0; x < halfPixel.outWidth; ++x) {
            CAPTURE(x, y);
            const size_t index = static_cast<size_t>(y) * halfPixel.outWidth + x;
            const int distance = std::abs(x + 64 - edge);
            REQUIRE(bilinearOutput[index] >= dark);
            REQUIRE(bilinearOutput[index] <= bright);
            if(distance >= 4) {
                REQUIRE(std::abs(bilinearOutput[index] - bicubicOutput[index]) <= 1);
            }
            if(bicubicOutput[index] < dark || bicubicOutput[index] > bright) ++bicubicOvershoots;
        }
    }
    REQUIRE(bicubicOvershoots >= halfPixel.outHeight);
}

TEST_CASE("Warp pipeline stops cleanly before the first frame and after a few frames", "[warp]") {
    const int framesBeforeStop = GENERATE(0, 3);
    CAPTURE(framesBeforeStop);
    std::mutex mutex;
    std::vector<std::string> errors;
    auto device = anyDevice();
    const int callback = device->addLogCallback([&](const dai::LogMessage& message) {
        std::lock_guard<std::mutex> lock(mutex);
        if(message.level >= dai::LogLevel::ERR) errors.push_back(message.nodeIdName + ": " + message.payload);
    });
    {
        dai::Pipeline pipeline(device);
        auto queues = createWarp(pipeline, geometricLaws()[1]);
        pipeline.start();
        for(int frame = 0; frame < framesBeforeStop; ++frame) warpFrame(queues, smoothFrame(frame));
        pipeline.stop();
        REQUIRE_FALSE(pipeline.isRunning());
    }
    device->removeLogCallback(callback);
    std::lock_guard<std::mutex> lock(mutex);
    CAPTURE(errors);
    REQUIRE(errors.empty());
}
