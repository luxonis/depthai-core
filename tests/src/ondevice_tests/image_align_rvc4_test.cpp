#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"
#include "image_align_test_helpers.hpp"

TEST_CASE("ImageAlign synthetic 3D point projections on device per backend preference") {
    for(auto backend : {dai::Backend::CPU, dai::Backend::GPU, dai::Backend::HW}) requireProjectedDepthPoints<dai::node::ImageAlign>(false, backend);
}

TEST_CASE("Align rebuilds depth maps after a non-frame message changes the transformation on device") {
    requireAlignRebuildsAfterNonFrameMessage(false);
}
TEST_CASE("Align synthetic 3D point projections on device") {
    requireProjectedDepthPoints<dai::node::Align>(false);
}

TEST_CASE("ImageAlign and Align keep independent depth caches on device") {
    dai::Pipeline pipeline;
    auto imageAlign = pipeline.create<dai::node::ImageAlign>();
    auto align = pipeline.create<dai::node::Align>();
    imageAlign->setRunOnHost(false);
    align->setRunOnHost(false);
    const std::array sourceQueues = {imageAlign->input.createInputQueue(), align->input.createInputQueue()};
    const std::array targetQueues = {imageAlign->inputAlignTo.createInputQueue(), align->inputAlignTo.createInputQueue()};
    const std::array outputQueues = {imageAlign->outputAligned.createOutputQueue(), align->outputAligned.createOutputQueue()};
    const std::array<std::array<float, 3>, 3> intrinsics = {{{250, 0, 159.5f}, {0, 250, 119.5f}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransform(320, 240, intrinsics, dai::CameraModel::Perspective, {}, targetExtrinsics);
    pipeline.start();
    for(int repeat = 0; repeat < 6; ++repeat) {
        for(size_t index = 0; index < sourceQueues.size(); ++index) {
            const bool positive = (index == 0) != (repeat >= 3);
            const float angle = (positive ? 10.0f : -7.0f) * 3.14159265358979323846f / 180.0f;
            const float sn = std::sin(angle), c = std::cos(angle);
            const float tx = positive ? 75.0f : -75.0f, tz = positive ? 50.0f : -30.0f;
            const dai::Extrinsics extrinsics({{c, 0, sn}, {0, 1, 0}, {-sn, 0, c}}, {tx, 0, tz}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
            const dai::ImgTransformation sourceTransform(320, 240, intrinsics, dai::CameraModel::Perspective, {}, extrinsics);
            auto source = makeRuntimeTransformationFrame(sourceTransform, dai::CameraBoardSocket::CAM_B, dai::ImgFrame::Type::RAW16, repeat);
            std::vector<uint8_t> pixels(320 * 240 * 2);
            for(size_t offset = 0; offset < pixels.size(); offset += 2) {
                pixels[offset] = 1000 & 0xff;
                pixels[offset + 1] = 1000 >> 8;
            }
            source->setData(std::move(pixels));
            targetQueues[index]->send(makeRuntimeTransformationFrame(targetTransform, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, repeat));
            sourceQueues[index]->send(source);
            auto output = outputQueues[index]->get<dai::ImgFrame>();
            REQUIRE(output != nullptr);
            REQUIRE(output->getSequenceNum() == repeat);
            const auto data = output->getData();
            for(int u : {130, 160, 190}) {
                const size_t offset = 120 * output->getStride() + u * 2;
                const uint16_t actual = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
                const float expected = (1000 + sn * tx + c * tz) / (sn * (u - 159.5f) / 250 + c);
                CAPTURE(repeat, index, u, actual, expected);
                REQUIRE(std::abs(actual - expected) <= 0.51f);
            }
        }
    }
    pipeline.stop();
}

TEST_CASE("Test ImageAlign synthetic depth to image host device parity per backend preference") {
    requireSyntheticBackendParity(false, {dai::Backend::CPU, dai::Backend::GPU, dai::Backend::HW});
}

namespace {
constexpr size_t NV12_BLOCK_SIZE = 80;

// Y, U and V of one block of the synthetic NV12 frame: each block has its own color, and all colors stay inside the RGB gamut.
std::array<uint8_t, 3> nv12BlockColor(size_t blockX, size_t blockY) {
    return {static_cast<uint8_t>(110 + 10 * blockY), static_cast<uint8_t>(96 + 8 * blockX), static_cast<uint8_t>(152 - 12 * blockY)};
}

// Padded like a camera frame: the chroma plane starts 16 rows after the end of the luma plane.
std::shared_ptr<dai::ImgFrame> makeNv12BlockFrame(const dai::ImgTransformation& transformation, dai::CameraBoardSocket camera) {
    auto frame = makeRuntimeTransformationFrame(transformation, camera, dai::ImgFrame::Type::NV12, 1);
    const auto [width, height] = transformation.getSize();
    const size_t chromaPlaneRow = height + 16;
    std::vector<uint8_t> data(width * chromaPlaneRow + width * height / 2, 0);
    for(size_t y = 0; y < height; ++y) {
        for(size_t x = 0; x < width; ++x) {
            data[y * width + x] = nv12BlockColor(x / NV12_BLOCK_SIZE, y / NV12_BLOCK_SIZE)[0];
        }
    }
    for(size_t y = 0; y < height / 2; ++y) {
        for(size_t x = 0; x < width / 2; ++x) {
            const auto color = nv12BlockColor(2 * x / NV12_BLOCK_SIZE, 2 * y / NV12_BLOCK_SIZE);
            data[width * chromaPlaneRow + y * width + 2 * x] = color[1];
            data[width * chromaPlaneRow + y * width + 2 * x + 1] = color[2];
        }
    }
    frame->fb.p1Offset = 0;
    frame->fb.p2Offset = static_cast<uint32_t>(width * chromaPlaneRow);
    frame->fb.p3Offset = frame->fb.p2Offset;
    frame->setData(std::move(data));
    return frame;
}

void runImageAlignNv12ChromaTest(bool runOnHost) {
    constexpr size_t width = 640;
    constexpr size_t height = 400;
    const std::array<std::array<float, 3>, 3> intrinsics = {{{640.0f, 0.0f, 320.0f}, {0.0f, 640.0f, 200.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics inputExtrinsics(identity, {70.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation inputTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, inputExtrinsics);
    const dai::ImgTransformation imageTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, imageExtrinsics);

    const auto input = makeNv12BlockFrame(inputTransformation, dai::CameraBoardSocket::CAM_B);
    const auto image = makeNv12BlockFrame(imageTransformation, dai::CameraBoardSocket::CAM_A);
    const auto aligned = alignSyntheticFrame(runOnHost, input, image);

    // Same intrinsics, a pure x baseline and no static depth plane: no shift, so each block keeps its place and color.
    const auto data = aligned->getData();
    const size_t stride = aligned->getStride();
    const size_t chromaOffset = aligned->fb.p2Offset;
    REQUIRE(data.size() >= chromaOffset + stride * height / 2);
    for(size_t blockY = 0; blockY < height / NV12_BLOCK_SIZE; ++blockY) {
        for(size_t blockX = 0; blockX < width / NV12_BLOCK_SIZE; ++blockX) {
            const size_t x = blockX * NV12_BLOCK_SIZE + NV12_BLOCK_SIZE / 2;
            const size_t y = blockY * NV12_BLOCK_SIZE + NV12_BLOCK_SIZE / 2;
            const auto expected = nv12BlockColor(blockX, blockY);
            const size_t chroma = chromaOffset + (y / 2) * stride + (x / 2) * 2;
            CAPTURE(blockX, blockY);
            CHECK(std::abs(data[y * stride + x] - expected[0]) <= 2);
            CHECK(std::abs(data[chroma] - expected[1]) <= 2);
            CHECK(std::abs(data[chroma + 1] - expected[2]) <= 2);
        }
    }
}
}  // namespace

TEST_CASE("Test ImageAlign keeps NV12 chroma on device") {
    runImageAlignNv12ChromaTest(false);
}
