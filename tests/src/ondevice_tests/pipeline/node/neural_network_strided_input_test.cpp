#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstring>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

constexpr unsigned PADDING_BYTES = 64;
constexpr unsigned PLANE_OFFSET = 128;

cv::Mat randomBgrImage(unsigned width, unsigned height, uint64_t seed) {
    cv::Mat image(static_cast<int>(height), static_cast<int>(width), CV_8UC3);
    cv::RNG rng(seed);
    rng.fill(image, cv::RNG::UNIFORM, 0, 256);
    return image;
}

std::shared_ptr<dai::ImgFrame> packedFrame(const cv::Mat& image) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setCvFrame(image, dai::ImgFrame::Type::BGR888i);
    return frame;
}

// Rows of image placed every stride bytes after offset, with 0xFF in the padding.
std::shared_ptr<dai::ImgFrame> stridedFrame(const cv::Mat& image, unsigned stride, unsigned offset) {
    const auto rowBytes = static_cast<unsigned>(image.cols * image.elemSize());
    REQUIRE(stride >= rowBytes);
    std::vector<uint8_t> data(offset + static_cast<size_t>(stride) * image.rows, 0xFF);
    for(int row = 0; row < image.rows; row++) {
        std::memcpy(data.data() + offset + static_cast<size_t>(row) * stride, image.ptr(row), rowBytes);
    }
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setData(std::move(data));
    frame->setType(dai::ImgFrame::Type::BGR888i);
    frame->setSize(image.cols, image.rows);
    frame->setStride(stride);
    frame->fb.p1Offset = offset;
    return frame;
}

// Packed data with a stride field that cannot describe it (programs that worked before the stride was read).
std::shared_ptr<dai::ImgFrame> packedFrameWithWrongStride(const cv::Mat& image, unsigned stride, size_t extraBytes = 0) {
    auto frame = packedFrame(image);
    if(extraBytes > 0) {
        auto data = frame->getData();
        std::vector<uint8_t> extended(data.begin(), data.end());
        extended.resize(extended.size() + extraBytes, 0xFF);
        frame->setData(std::move(extended));
    }
    frame->setStride(stride);
    return frame;
}

std::vector<uint8_t> outputBytes(const std::shared_ptr<dai::MessageQueue>& queue) {
    bool timedOut = false;
    auto output = queue->get<dai::NNData>(std::chrono::seconds(10), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(output != nullptr);
    auto data = output->getData();
    return {data.begin(), data.end()};
}

size_t differentBytes(const std::vector<uint8_t>& actual, const std::vector<uint8_t>& expected) {
    REQUIRE(actual.size() == expected.size());
    size_t count = 0;
    for(size_t i = 0; i < actual.size(); i++) {
        count += actual[i] != expected[i];
    }
    return count;
}

}  // namespace

TEST_CASE("RVC4 NeuralNetwork gives the same output for a strided and a packed main input", "[rvc4]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test");
    }
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());

    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    auto inputQueue = nn->input.createInputQueue();
    auto outputQueue = nn->out.createOutputQueue();
    pipeline.start();

    const auto image = randomBgrImage(inputSize->first, inputSize->second, 1);
    const auto rowBytes = static_cast<unsigned>(inputSize->first * 3);

    inputQueue->send(packedFrame(image));
    const auto packed = outputBytes(outputQueue);
    inputQueue->send(packedFrame(image));
    REQUIRE(differentBytes(outputBytes(outputQueue), packed) == 0);

    inputQueue->send(stridedFrame(image, rowBytes + PADDING_BYTES, 0));
    CHECK(differentBytes(outputBytes(outputQueue), packed) == 0);

    inputQueue->send(stridedFrame(image, rowBytes + PADDING_BYTES, PLANE_OFFSET));
    CHECK(differentBytes(outputBytes(outputQueue), packed) == 0);

    inputQueue->send(stridedFrame(image, rowBytes, PLANE_OFFSET));
    CHECK(differentBytes(outputBytes(outputQueue), packed) == 0);
}

TEST_CASE("RVC4 NeuralNetwork gives the same output for a strided and a packed input of the inputs map", "[rvc4]") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test");
    }
    constexpr unsigned SIZE = 256;
    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setModelPath(dai::getModelFromZoo(dai::NNModelDescription{"depthai-test-models/simple-concatenate-model", "RVC4"}));
    auto image1Queue = nn->inputs["image1"].createInputQueue();
    auto image2Queue = nn->inputs["image2"].createInputQueue();
    auto outputQueue = nn->out.createOutputQueue();
    pipeline.start();

    const auto image1 = randomBgrImage(SIZE, SIZE, 2);
    const auto image2 = randomBgrImage(SIZE, SIZE, 3);
    const auto run = [&](const std::shared_ptr<dai::ImgFrame>& frame1) {
        image1Queue->send(frame1);
        image2Queue->send(packedFrame(image2));
        return outputBytes(outputQueue);
    };

    const auto packed = run(packedFrame(image1));
    REQUIRE(differentBytes(run(packedFrame(image1)), packed) == 0);
    CHECK(differentBytes(run(stridedFrame(image1, SIZE * 3 + PADDING_BYTES, 0)), packed) == 0);
    CHECK(differentBytes(run(stridedFrame(image1, SIZE * 3 + PADDING_BYTES, PLANE_OFFSET)), packed) == 0);
    CHECK(differentBytes(run(stridedFrame(image1, SIZE * 3, PLANE_OFFSET)), packed) == 0);
    CHECK(differentBytes(run(packedFrameWithWrongStride(image1, SIZE)), packed) == 0);
}

TEST_CASE("RVC4 NeuralNetwork reads packed data with a wrong stride field as packed", "[rvc4]") {
    // yolov6-nano input is 512x384: the width in pixels, the stride of a 1920 wide frame, one byte more than the row,
    // and the width in pixels with bytes after the packed data.
    const auto [stride, extraBytes] = GENERATE(table<unsigned, size_t>({{512, 0}, {1920 * 3, 0}, {512 * 3 + 1, 0}, {512, 4096}}));
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        SKIP("RVC4-only test");
    }
    const dai::NNArchive archive{dai::getModelFromZoo(dai::NNModelDescription{"yolov6-nano", "RVC4"})};
    const auto inputSize = archive.getInputSize();
    REQUIRE(inputSize.has_value());

    auto nn = pipeline.create<dai::node::NeuralNetwork>();
    nn->setNNArchive(archive);
    auto inputQueue = nn->input.createInputQueue();
    auto outputQueue = nn->out.createOutputQueue();
    pipeline.start();

    REQUIRE(inputSize->first == 512);
    const auto image = randomBgrImage(inputSize->first, inputSize->second, 1);

    inputQueue->send(packedFrame(image));
    const auto packed = outputBytes(outputQueue);

    INFO("stride " << stride << ", extra bytes " << extraBytes);
    inputQueue->send(packedFrameWithWrongStride(image, stride, extraBytes));
    CHECK(differentBytes(outputBytes(outputQueue), packed) == 0);
}
