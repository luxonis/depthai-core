#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <type_traits>
#include <vector>

#include "depthai/depthai.hpp"

namespace {
void requireInputMetadata(const dai::ImgFrame& aligned, const dai::ImgFrame& inputFrame) {
    REQUIRE(aligned.getType() == inputFrame.getType());
    REQUIRE(aligned.getBytesPerPixel() == inputFrame.getBytesPerPixel());
    REQUIRE(aligned.getSequenceNum() == inputFrame.getSequenceNum());
    REQUIRE(aligned.getTimestamp() == inputFrame.getTimestamp());
    REQUIRE(aligned.getTimestampDevice() == inputFrame.getTimestampDevice());
    REQUIRE(aligned.getTimestampSystem() == inputFrame.getTimestampSystem());
    REQUIRE(aligned.category == inputFrame.category);
    REQUIRE(aligned.event == inputFrame.event);
    REQUIRE(aligned.cam.exposureTimeUs == inputFrame.cam.exposureTimeUs);
    REQUIRE(aligned.cam.sensitivityIso == inputFrame.cam.sensitivityIso);
    REQUIRE(aligned.cam.lensPosition == inputFrame.cam.lensPosition);
    REQUIRE(aligned.cam.wbColorTemp == inputFrame.cam.wbColorTemp);
    REQUIRE(aligned.cam.lensPositionRaw == inputFrame.cam.lensPositionRaw);
    REQUIRE(aligned.cam.fsync == inputFrame.cam.fsync);
    REQUIRE(aligned.cam.sensorMode == inputFrame.cam.sensorMode);
    REQUIRE(aligned.cam.fps == inputFrame.cam.fps);
    REQUIRE(aligned.cam.sensorTemperatureC == inputFrame.cam.sensorTemperatureC);
}

void requireAlignedFrameMetadata(const dai::ImgFrame& aligned, const dai::ImgFrame& alignToFrame) {
    REQUIRE(aligned.getWidth() == alignToFrame.getWidth());
    REQUIRE(aligned.getHeight() == alignToFrame.getHeight());
    REQUIRE(aligned.getSourceWidth() == alignToFrame.getSourceWidth());
    REQUIRE(aligned.getSourceHeight() == alignToFrame.getSourceHeight());
    REQUIRE(aligned.validateTransformations());

    if(aligned.getType() == dai::ImgFrame::Type::NV12) {
        REQUIRE(aligned.getPlaneHeight() == aligned.getHeight());
        REQUIRE(aligned.fb.p1Offset == 0);
        REQUIRE(aligned.fb.p2Offset == aligned.getStride() * aligned.getHeight());
        REQUIRE(aligned.fb.p3Offset == aligned.fb.p2Offset);
    } else if(aligned.getType() == dai::ImgFrame::Type::YUV420p) {
        REQUIRE(aligned.getPlaneHeight() == aligned.getHeight());
        REQUIRE(aligned.fb.p1Offset == 0);
        REQUIRE(aligned.fb.p2Offset == aligned.getStride() * aligned.getHeight());
        REQUIRE(aligned.fb.p3Offset == aligned.fb.p2Offset + (aligned.getStride() / 2) * (aligned.getHeight() / 2));
    }
}

std::shared_ptr<dai::ImgFrame> makeRuntimeTransformationFrame(const dai::ImgTransformation& transformation,
                                                              dai::CameraBoardSocket camera,
                                                              dai::ImgFrame::Type frameType,
                                                              int64_t sequenceNum) {
    const auto [width, height] = transformation.getSize();
    const auto [sourceWidth, sourceHeight] = transformation.getSourceSize();
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setSourceSize(sourceWidth, sourceHeight);
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(frameType);
    const size_t bytesPerPixel = static_cast<size_t>(frame->getBytesPerPixel());
    frame->setStride(width * bytesPerPixel);
    frame->setInstanceNum(static_cast<uint32_t>(camera));
    frame->setSequenceNum(sequenceNum);
    std::vector<uint8_t> data(width * height * bytesPerPixel);
    for(size_t i = 0; i < data.size(); ++i) {
        data[i] = static_cast<uint8_t>((i * 17) % 65536);
    }
    frame->setData(std::move(data));
    frame->setTransformation(transformation);
    REQUIRE(frame->validateTransformations());
    return frame;
}

template <typename AlignNode = dai::node::ImageAlign>
std::shared_ptr<dai::ImgFrame> alignSyntheticFrame(bool runOnHost,
                                                   const std::shared_ptr<dai::ImgFrame>& input,
                                                   const std::shared_ptr<dai::ImgFrame>& image,
                                                   dai::Backend backend = dai::Backend::AUTO) {
    dai::Pipeline pipeline(!runOnHost);
    auto align = pipeline.create<AlignNode>();
    if constexpr(std::is_same_v<AlignNode, dai::node::ImageAlign>) align->setBackend(backend);
    align->setRunOnHost(runOnHost);
    auto inputQueue = align->input.createInputQueue();
    auto imageQueue = align->inputAlignTo.createInputQueue();
    auto outputQueue = align->outputAligned.createOutputQueue();

    pipeline.start();
    imageQueue->send(image);
    inputQueue->send(input);
    auto output = outputQueue->template get<dai::ImgFrame>();
    REQUIRE(output != nullptr);
    requireAlignedFrameMetadata(*output, *image);
    requireInputMetadata(*output, *input);
    REQUIRE(output->transformation.isAlignedTo(image->transformation));
    pipeline.stop();
    return output;
}

template <typename AlignNode = dai::node::ImageAlign>
std::shared_ptr<dai::ImgFrame> alignSyntheticDepth(bool runOnHost,
                                                   const dai::ImgTransformation& depthTransformation,
                                                   const dai::ImgTransformation& imageTransformation,
                                                   const std::vector<uint8_t>& inputDepthPixels = {},
                                                   dai::Backend backend = dai::Backend::AUTO) {
    auto depth = makeRuntimeTransformationFrame(depthTransformation, dai::CameraBoardSocket::CAM_B, dai::ImgFrame::Type::RAW16, 1);
    auto image = makeRuntimeTransformationFrame(imageTransformation, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, 1);
    depth->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(1100000000)));
    depth->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::nanoseconds(1200000000)));
    depth->setTimestampSystem(
        std::chrono::system_clock::time_point(std::chrono::duration_cast<std::chrono::system_clock::duration>(std::chrono::nanoseconds(1300000000))));
    const auto [width, height] = depthTransformation.getSize();
    std::vector<uint8_t> depthPixels(width * height * 2);
    for(size_t y = 0; y < height; ++y) {
        for(size_t x = 0; x < width; ++x) {
            const uint16_t millimeters = static_cast<uint16_t>(1000 + 7 * x + 11 * y);
            const size_t offset = 2 * (y * width + x);
            depthPixels[offset] = static_cast<uint8_t>(millimeters);
            depthPixels[offset + 1] = static_cast<uint8_t>(millimeters >> 8);
        }
    }
    if(!inputDepthPixels.empty()) {
        REQUIRE(inputDepthPixels.size() == depthPixels.size());
        depthPixels = inputDepthPixels;
    }
    depth->setData(std::move(depthPixels));
    return alignSyntheticFrame<AlignNode>(runOnHost, depth, image, backend);
}

template <typename AlignNode>
void requireProjectedDepthPoints(bool runOnHost, dai::Backend backend = dai::Backend::AUTO) {
    CAPTURE(backend);
    constexpr int width = 320, height = 240;
    constexpr float fx = 250.0f, fy = 250.0f, cx = 159.5f, cy = 119.5f;
    const std::array<std::array<float, 3>, 3> intrinsics = {{{fx, 0, cx}, {0, fy, cy}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const dai::Extrinsics targetExtrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation targetTransform(width, height, intrinsics, dai::CameraModel::Perspective, {}, targetExtrinsics);
    const std::vector<std::array<float, 3>> points = {{{-200, -120, 1000}}, {{150, 80, 1200}}, {{-140, 90, 700}}, {{250, -80, 1000}}};
    const auto project = [&](const std::array<float, 3>& point) { return std::array<float, 2>{fx * point[0] / point[2] + cx, fy * point[1] / point[2] + cy}; };
    for(const auto& geometry : {std::array<float, 4>{10, 75, 50, 0}, {0, 75, 0, 0}, {-7, -75, -30, 0}, {10, 75, 50, 6}, {0, 75, 0, 6}}) {
        const float angle = geometry[0] * 3.14159265358979323846f / 180.0f;
        const float c = std::cos(angle), sn = std::sin(angle);
        const float pitch = geometry[3] * 3.14159265358979323846f / 180.0f;
        const float cp = std::cos(pitch), sp = std::sin(pitch);
        const std::vector<std::vector<float>> rotation = {{c, sn * sp, sn * cp}, {0, cp, -sp}, {-sn, c * sp, c * cp}};
        const dai::Extrinsics sourceExtrinsics(rotation, {geometry[1], 0, geometry[2]}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation sourceTransform(width, height, intrinsics, dai::CameraModel::Perspective, {}, sourceExtrinsics);
        std::vector<uint8_t> pixels(width * height * 2, 0);
        for(const auto& point : points) {
            const auto sourcePixel = project(point);
            const int u = std::lround(sourcePixel[0]), v = std::lround(sourcePixel[1]);
            REQUIRE(u > 1);
            REQUIRE(u < width - 2);
            REQUIRE(v > 1);
            REQUIRE(v < height - 2);
            for(int dy = -1; dy <= 1; ++dy) {
                for(int dx = -1; dx <= 1; ++dx) {
                    const auto offset = 2 * ((v + dy) * width + u + dx);
                    const auto depth = static_cast<uint16_t>(point[2]);
                    pixels[offset] = static_cast<uint8_t>(depth);
                    pixels[offset + 1] = static_cast<uint8_t>(depth >> 8);
                }
            }
        }
        const auto output = alignSyntheticDepth<AlignNode>(runOnHost, sourceTransform, targetTransform, pixels, backend);
        const auto data = output->getData();
        const auto stride = output->getStride();
        REQUIRE(stride >= width * 2);
        REQUIRE(data.size() >= stride * height);
        for(const auto& point : points) {
            const float rotatedZ = sp * point[1] + cp * point[2];
            const std::array<float, 3> targetPoint = {
                c * point[0] + sn * rotatedZ + geometry[1], cp * point[1] - sp * point[2], -sn * point[0] + c * rotatedZ + geometry[2]};
            REQUIRE(targetPoint[2] > 0);
            const auto targetPixel = project(targetPoint);
            CAPTURE(geometry, point, targetPoint, targetPixel);
            float closestDistanceSquared = std::numeric_limits<float>::infinity();
            uint16_t closestDepth = 0;
            for(int y = std::lround(targetPixel[1]) - 3; y <= std::lround(targetPixel[1]) + 3; ++y) {
                for(int x = std::lround(targetPixel[0]) - 3; x <= std::lround(targetPixel[0]) + 3; ++x) {
                    if(x < 0 || x >= width || y < 0 || y >= height) continue;
                    const auto offset = y * stride + x * 2;
                    const uint16_t depth = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
                    if(depth == 0) continue;
                    const float dx = x - targetPixel[0], dy = y - targetPixel[1];
                    const float distanceSquared = dx * dx + dy * dy;
                    if(distanceSquared < closestDistanceSquared) {
                        closestDistanceSquared = distanceSquared;
                        closestDepth = depth;
                    }
                }
            }
            REQUIRE(closestDistanceSquared <= 4.0f);
            REQUIRE(std::abs(static_cast<float>(closestDepth) - targetPoint[2]) <= 3.0f);
            const float baseline = std::hypot(geometry[1], geometry[2]);
            const float disparityProjected = fx * baseline / targetPoint[2];
            const float disparityAligned = fx * baseline / closestDepth;
            const float disparityDifference = disparityProjected - disparityAligned;
            CAPTURE(disparityProjected, disparityAligned, disparityDifference);
            REQUIRE(std::abs(disparityDifference) <= 0.2f);
        }
    }
}

void requireAlignRebuildsAfterNonFrameMessage(bool runOnHost) {
    constexpr int width = 160, height = 120;
    const std::array<std::array<float, 3>, 3> k = {{{160, 0, 79.5f}, {0, 160, 59.5f}, {0, 0, 1}}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const auto transform = [&](float baseline) {
        return dai::ImgTransformation(width,
                                      height,
                                      k,
                                      dai::CameraModel::Perspective,
                                      {},
                                      dai::Extrinsics(identity, {baseline, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
    };
    const auto targetTransform = transform(0), firstSource = transform(75), secondSource = transform(-40);
    std::vector<uint8_t> pixels(width * height * 2);
    for(int y = 0; y < height; ++y)
        for(int x = 0; x < width; ++x) {
            const auto depth = static_cast<uint16_t>(1000 + 7 * x + 11 * y);
            pixels[2 * (y * width + x)] = static_cast<uint8_t>(depth);
            pixels[2 * (y * width + x) + 1] = static_cast<uint8_t>(depth >> 8);
        }
    const auto depthFrame = [&](const dai::ImgTransformation& source, int64_t sequence) {
        auto frame = makeRuntimeTransformationFrame(source, dai::CameraBoardSocket::CAM_B, dai::ImgFrame::Type::RAW16, sequence);
        frame->setData(pixels);
        return frame;
    };
    const auto expected = alignSyntheticDepth<dai::node::Align>(runOnHost, secondSource, targetTransform, pixels);

    dai::Pipeline pipeline(!runOnHost);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(runOnHost);
    auto sources = align->input.createInputQueue();
    auto targets = align->inputAlignTo.createInputQueue();
    auto outputs = align->outputAligned.createOutputQueue();
    pipeline.start();
    const auto sendTarget = [&] {
        targets->send(makeRuntimeTransformationFrame(targetTransform, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, 0));
    };
    sendTarget();
    sources->send(depthFrame(firstSource, 0));
    REQUIRE(outputs->get<dai::ImgFrame>() != nullptr);
    auto tracklets = std::make_shared<dai::Tracklets>();
    tracklets->setTransformation(secondSource);
    sendTarget();
    sources->send(tracklets);
    REQUIRE(outputs->get<dai::Tracklets>() != nullptr);
    sendTarget();
    sources->send(depthFrame(secondSource, 2));
    const auto output = outputs->get<dai::ImgFrame>();
    REQUIRE(output != nullptr);
    pipeline.stop();

    const auto actual = output->getData();
    const auto reference = expected->getData();
    REQUIRE(output->getStride() == expected->getStride());
    REQUIRE(std::equal(actual.begin(), actual.end(), reference.begin(), reference.end()));
}

constexpr size_t NV12_BLOCK_SIZE = 80;

std::array<uint8_t, 3> nv12BlockColor(size_t blockX, size_t blockY) {
    return {static_cast<uint8_t>(110 + 10 * blockY), static_cast<uint8_t>(96 + 8 * blockX), static_cast<uint8_t>(152 - 12 * blockY)};
}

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

TEST_CASE("Test ImageAlign keeps NV12 chroma on device") {
    runImageAlignNv12ChromaTest(false);
}

namespace {
struct AlignRun {
    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::ImageAlign> align = pipeline.create<dai::node::ImageAlign>();
    std::shared_ptr<dai::InputQueue> sources = align->input.createInputQueue(), targets = align->inputAlignTo.createInputQueue(),
                                     configs = align->inputConfig.createInputQueue();
    std::shared_ptr<dai::MessageQueue> outputs = align->outputAligned.createOutputQueue();
    AlignRun(bool runOnHost, dai::Backend backend, const std::shared_ptr<dai::ImgFrame>& target) : pipeline(!runOnHost) {
        align->setRunOnHost(runOnHost);
        align->setBackend(backend);
        align->inputConfig.setWaitForMessage(true);
        pipeline.start();
        targets->send(target);
    }
    ~AlignRun() {
        pipeline.stop();
    }
    std::shared_ptr<dai::ImgFrame> operator()(const std::shared_ptr<dai::ImgFrame>& source, uint16_t plane) {
        auto config = std::make_shared<dai::ImageAlignConfig>();
        config->staticDepthPlane = plane;
        configs->send(config);
        sources->send(source);
        bool timedOut = false;
        auto output = outputs->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(output != nullptr);
        REQUIRE(output->getSequenceNum() == source->getSequenceNum());
        return output;
    }
};

std::vector<uint16_t> depthOf(const dai::ImgFrame& frame) {
    const auto data = frame.getData();
    std::vector<uint16_t> depth(static_cast<size_t>(frame.getWidth()) * frame.getHeight());
    for(size_t y = 0; y < frame.getHeight(); ++y)
        for(size_t x = 0; x < frame.getWidth(); ++x) {
            const size_t offset = y * frame.getStride() + x * 2;
            depth[y * frame.getWidth() + x] = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
        }
    return depth;
}

std::vector<uint8_t> pixelsOf(const dai::ImgFrame& frame) {
    const auto data = frame.getData();
    const size_t row = frame.getWidth() * frame.getBytesPerPixel();
    std::vector<uint8_t> pixels;
    for(size_t y = 0; y < frame.getHeight(); ++y) pixels.insert(pixels.end(), data.begin() + y * frame.getStride(), data.begin() + y * frame.getStride() + row);
    return pixels;
}

struct Step {
    uint16_t plane;
    int scale, padding;
    float rotation;
    dai::ImgFrame::Type type;
};

std::shared_ptr<dai::ImgFrame> stepFrame(const dai::ImgTransformation& base, const Step& step, int64_t sequenceNum) {
    auto transformation = base;
    if(step.scale > 1) transformation.addScale(1.0f / step.scale, 1.0f / step.scale);
    const auto [width, height] = transformation.getSize();
    if(step.rotation != 0) transformation.addRotation(step.rotation, {width / 2.0f, height / 2.0f});
    auto frame = makeRuntimeTransformationFrame(transformation, dai::CameraBoardSocket::CAM_B, step.type, sequenceNum);
    const int bytesPerPixel = step.type == dai::ImgFrame::Type::RAW16 ? 2 : 1;
    const size_t stride = (width + step.padding) * bytesPerPixel;
    std::vector<uint8_t> pixels(stride * height, 0xff);
    for(size_t y = 0; y < height; ++y) {
        for(size_t x = 0; x < width; ++x) {
            const size_t u = x * step.scale, v = y * step.scale;
            const bool box = u >= 100 && u < 180 && v >= 60 && v < 180;
            const uint16_t depth = box ? 700 + u : 2500 + 3 * u + 2 * v;
            const size_t offset = y * stride + x * bytesPerPixel;
            if(bytesPerPixel == 1) {
                pixels[offset] = static_cast<uint8_t>((u * 29 + v * 71) % 251);
            } else {
                pixels[offset] = static_cast<uint8_t>(depth);
                pixels[offset + 1] = static_cast<uint8_t>(depth >> 8);
            }
        }
    }
    frame->setStride(stride);
    frame->setData(std::move(pixels));
    return frame;
}
}  // namespace

TEST_CASE(
    "ImageAlign on device follows run-time planes and input changes: depth equals a new host node on each backend, and a state gives the same pixels again") {
    constexpr int width = 320, height = 240;
    const std::array<std::array<float, 3>, 3> k = {{{250, 0, 159.5f}, {0, 250, 119.5f}, {0, 0, 1}}};
    const dai::ImgTransformation targetTransform(
        width,
        height,
        k,
        dai::CameraModel::Perspective,
        {},
        dai::Extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
    const auto target = makeRuntimeTransformationFrame(targetTransform, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, 0);
    const float angle = 10.0f * 3.14159265358979323846f / 180.0f;
    const std::vector<std::vector<float>> yaw = {{std::cos(angle), 0, std::sin(angle)}, {0, 1, 0}, {-std::sin(angle), 0, std::cos(angle)}};
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    using Type = dai::ImgFrame::Type;
    const std::vector<Step> steps = {{0, 1, 0, 0, Type::RAW16},
                                     {1000, 1, 0, 0, Type::RAW16},
                                     {600, 1, 0, 0, Type::RAW16},
                                     {0, 1, 0, 0, Type::RAW16},
                                     {0, 2, 0, 0, Type::RAW16},
                                     {0, 1, 8, 0, Type::RAW16},
                                     {0, 1, 0, 4, Type::RAW16},
                                     {1000, 1, 0, 0, Type::GRAY8},
                                     {0, 2, 0, 0, Type::RAW16},
                                     {1000, 1, 0, 0, Type::GRAY8},
                                     {0, 1, 0, 0, Type::RAW16}};
    for(const bool rotated : {false, true}) {
        const dai::ImgTransformation sourceTransform(
            width,
            height,
            k,
            dai::CameraModel::Perspective,
            {},
            dai::Extrinsics(rotated ? yaw : identity, {75, 0, rotated ? 50.0f : 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
        for(const auto backend : {dai::Backend::AUTO, dai::Backend::CPU, dai::Backend::GPU, dai::Backend::HW}) {
            AlignRun device(false, backend, target);
            std::vector<std::vector<uint8_t>> firstOutputs(steps.size());
            for(size_t index = 0; index < steps.size(); ++index) {
                const auto& step = steps[index];
                CAPTURE(rotated, backend, index, step.plane, step.scale, step.padding, step.rotation, step.type);
                const auto source = stepFrame(sourceTransform, step, static_cast<int64_t>(index));
                const auto output = device(source, step.plane);
                REQUIRE(output->getWidth() == width);
                REQUIRE(output->getHeight() == height);
                REQUIRE(output->getType() == step.type);
                REQUIRE(output->transformation.isAlignedTo(targetTransform));
                const auto pixels = pixelsOf(*output);
                REQUIRE(std::count(pixels.begin(), pixels.end(), 0) < static_cast<std::ptrdiff_t>(pixels.size() / 2));
                for(size_t earlier = 0; earlier < index; ++earlier) {
                    const auto& other = steps[earlier];
                    if(other.plane == step.plane && other.scale == step.scale && other.rotation == step.rotation && other.type == step.type
                       && (backend != dai::Backend::GPU || other.padding == step.padding))
                        CHECK(pixels == firstOutputs[earlier]);
                }
                firstOutputs[index] = pixels;
                if(step.type != Type::RAW16) continue;
                AlignRun host(true, dai::Backend::CPU, target);
                const auto expected = depthOf(*host(source, step.plane)), actual = depthOf(*output);
                size_t mismatches = 0;
                for(size_t i = 0; i < actual.size(); ++i) mismatches += actual[i] != expected[i];
                const bool gpu = backend == dai::Backend::GPU && step.plane == 0 && step.padding == 0;
                CHECK(mismatches <= (gpu ? actual.size() / 10000 : 0));
                if(rotated || step.plane == 0 || step.rotation != 0 || step.scale != 1) continue;
                const int shift = static_cast<int>(std::lround(250.0 * 75.0 / step.plane));
                const auto input = depthOf(*source);
                for(int y = 0; y < height; ++y)
                    for(int x = shift + 1; x < width - 1; ++x) REQUIRE(actual[y * width + x] == input[y * width + x - shift]);
            }
        }
    }
}
