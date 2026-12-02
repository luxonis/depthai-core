#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <vector>

#include "depthai/depthai.hpp"

using namespace std;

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

void runImageAlignTest(bool useDepth, bool runOnHost, dai::ImgResizeMode resizeMode) {
    dai::Pipeline p;
    auto rgbCam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_A);
    auto leftCam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto rightCam = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    std::shared_ptr<dai::node::StereoDepth> stereo;
    auto align = p.create<dai::node::ImageAlign>();
    auto* rgbOut = rgbCam->requestOutput({1280, 640}, std::nullopt, resizeMode, std::nullopt, true);
    auto* leftOut = leftCam->requestOutput({1280, 800}, std::nullopt);
    auto* rightOut = rightCam->requestOutput({1280, 800}, std::nullopt);

    if(useDepth) {
        stereo = p.create<dai::node::StereoDepth>();
        leftOut->link(stereo->left);
        rightOut->link(stereo->right);
        stereo->depth.link(align->input);
    } else {
        leftOut->link(align->input);
        rightOut->createOutputQueue();  // TODO remove once left&rgb only streaming on RVC4 is supported
    }
    rgbOut->link(align->inputAlignTo);

    if(!useDepth) {
        align->initialConfig->staticDepthPlane = 0x5AB1;
    }
    if(runOnHost) {
        align->setRunOnHost(true);
    }

    auto alignedQueue = align->outputAligned.createOutputQueue();
    auto passthroughQueue = align->passthroughInput.createOutputQueue();
    auto alignToQueue = rgbOut->createOutputQueue();
    p.start();

    auto alignToFrame = alignToQueue->get<dai::ImgFrame>();
    REQUIRE(alignToFrame != nullptr);
    const auto alignToIntrinsics = alignToFrame->transformation.getIntrinsicMatrix();

    constexpr size_t N = 20;
    for(size_t i = 0; i < N; ++i) {
        auto aligned = alignedQueue->get<dai::ImgFrame>();
        REQUIRE(aligned != nullptr);
        requireAlignedFrameMetadata(*aligned, *alignToFrame);
        auto inputFrame = passthroughQueue->get<dai::ImgFrame>();
        REQUIRE(inputFrame != nullptr);
        requireInputMetadata(*aligned, *inputFrame);
        REQUIRE(aligned->transformation.isAlignedTo(alignToFrame->transformation));
        REQUIRE(aligned->getInstanceNum() == alignToFrame->getInstanceNum());
    }
    p.stop();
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

std::shared_ptr<dai::ImgFrame> alignSyntheticFrame(bool runOnHost, const std::shared_ptr<dai::ImgFrame>& input, const std::shared_ptr<dai::ImgFrame>& image) {
    dai::Pipeline pipeline(!runOnHost);
    auto align = pipeline.create<dai::node::ImageAlign>();
    align->setRunOnHost(runOnHost);
    auto inputQueue = align->input.createInputQueue();
    auto imageQueue = align->inputAlignTo.createInputQueue();
    auto outputQueue = align->outputAligned.createOutputQueue();

    pipeline.start();
    imageQueue->send(image);
    inputQueue->send(input);
    auto output = outputQueue->get<dai::ImgFrame>();
    REQUIRE(output != nullptr);
    requireAlignedFrameMetadata(*output, *image);
    requireInputMetadata(*output, *input);
    REQUIRE(output->transformation.isAlignedTo(image->transformation));
    pipeline.stop();
    return output;
}

std::shared_ptr<dai::ImgFrame> alignSyntheticDepth(bool runOnHost,
                                                   const dai::ImgTransformation& depthTransformation,
                                                   const dai::ImgTransformation& imageTransformation,
                                                   const std::vector<uint8_t>& inputDepthPixels = {}) {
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
    return alignSyntheticFrame(runOnHost, depth, image);
}

TEST_CASE("Test ImageAlign node image to image alignment") {
    bool useDepth = false;
    bool runOnHost = false;
    for(const auto resizeMode : {dai::ImgResizeMode::CROP, dai::ImgResizeMode::LETTERBOX, dai::ImgResizeMode::STRETCH}) {
        runImageAlignTest(useDepth, runOnHost, resizeMode);
    }
}

TEST_CASE("Test ImageAlign node depth to image alignment") {
    bool useDepth = true;
    bool runOnHost = false;
    for(const auto resizeMode : {dai::ImgResizeMode::CROP, dai::ImgResizeMode::LETTERBOX, dai::ImgResizeMode::STRETCH}) {
        runImageAlignTest(useDepth, runOnHost, resizeMode);
    }
}

TEST_CASE("Test ImageAlign node image to image alignment on host") {
    bool useDepth = false;
    bool runOnHost = true;
    for(const auto resizeMode : {dai::ImgResizeMode::CROP, dai::ImgResizeMode::LETTERBOX, dai::ImgResizeMode::STRETCH}) {
        runImageAlignTest(useDepth, runOnHost, resizeMode);
    }
}

TEST_CASE("Test ImageAlign node depth to image alignment on host") {
    bool useDepth = true;
    bool runOnHost = true;
    for(const auto resizeMode : {dai::ImgResizeMode::CROP, dai::ImgResizeMode::LETTERBOX, dai::ImgResizeMode::STRETCH}) {
        runImageAlignTest(useDepth, runOnHost, resizeMode);
    }
}

TEST_CASE("Test ImageAlign synthetic depth to image host device parity") {
    constexpr size_t width = 64;
    constexpr size_t height = 48;
    const std::array<std::array<float, 3>, 3> intrinsics = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identityRotation = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics depthExtrinsics(identityRotation, {70.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics imageExtrinsics(identityRotation, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation depthTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, depthExtrinsics);
    const dai::ImgTransformation imageTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, imageExtrinsics);

    const auto host = alignSyntheticDepth(true, depthTransformation, imageTransformation);
    const auto device = alignSyntheticDepth(false, depthTransformation, imageTransformation);
    const size_t imageBytes = width * height * 2;
    const auto hostData = host->getData();
    const auto deviceData = device->getData();
    REQUIRE(hostData.size() >= imageBytes);
    REQUIRE(deviceData.size() >= imageBytes);
    REQUIRE(std::any_of(hostData.begin(), hostData.begin() + imageBytes, [](uint8_t pixel) { return pixel != 0; }));
    REQUIRE(std::equal(hostData.begin(), hostData.begin() + imageBytes, deviceData.begin()));
}

void runImageAlignRotatedCoverageTest(bool runOnHost, bool distorted = false) {
    const std::array<std::array<float, 3>, 3> depthK = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    auto imageK = depthK;
    imageK[0][2] = 64.0f;
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation imageTransformation(128, 48, imageK, dai::CameraModel::Perspective, {}, imageExtrinsics);
    const std::vector<float> distortion = distorted ? std::vector<float>{-8.0f / 27.0f, 0, 0, 0, 0} : std::vector<float>{};
    for(const float sign : {-1.0f, 1.0f}) {
        CAPTURE(sign);
        const float angle = sign * 20.0f * 3.14159265f / 180.0f;
        const std::vector<std::vector<float>> rotation = {
            {std::cos(angle), 0.0f, std::sin(angle)}, {0.0f, 1.0f, 0.0f}, {-std::sin(angle), 0.0f, std::cos(angle)}};
        const dai::Extrinsics depthExtrinsics(rotation, {sign * 70.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, depthK, dai::CameraModel::Perspective, distortion, depthExtrinsics);
        const auto aligned = alignSyntheticDepth(runOnHost, depthTransformation, imageTransformation);

        // Project a source point near the outer edge into the target independently of the rectification maps.
        const auto r = depthTransformation.getRotationMatrixTo(imageTransformation);
        const auto t = depthTransformation.getTranslationVectorTo(imageTransformation, false, dai::LengthUnit::MILLIMETER);
        // This known ray lands exactly on an integer source pixel, with or without radial distortion.
        const float rayX = sign * 0.375f;
        const float sourceX = 32.0f + 64.0f * rayX * (1.0f + (distorted ? distortion[0] * rayX * rayX : 0.0f));
        REQUIRE(std::abs(sourceX - std::round(sourceX)) < 1e-4f);
        const float z = 1000.0f + 7.0f * sourceX + 11.0f * 24.0f;
        const float x = rayX * z;
        const float targetX = r[0][0] * x + r[0][2] * z + t[0];
        const float targetZ = r[2][0] * x + r[2][2] * z + t[2];
        const int u = static_cast<int>(std::lround(64.0f * targetX / targetZ + 64.0f));
        REQUIRE(u >= 2);
        REQUIRE(u < 126);
        const auto data = aligned->getData();
        for(int dx = -1; dx <= 1; ++dx) {
            const size_t offset = 2 * (24 * 128 + u + dx);
            const uint16_t depth = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
            REQUIRE(depth > 1000);
        }
    }
}

TEST_CASE("Test ImageAlign preserves rotated depth coverage on host") {
    runImageAlignRotatedCoverageTest(true);
}

TEST_CASE("Test ImageAlign preserves rotated depth coverage on device") {
    runImageAlignRotatedCoverageTest(false);
}

TEST_CASE("Test ImageAlign preserves distorted depth coverage on host") {
    runImageAlignRotatedCoverageTest(true, true);
}

TEST_CASE("Test ImageAlign preserves distorted depth coverage on device") {
    runImageAlignRotatedCoverageTest(false, true);
}

namespace {
void runImageAlignZeroShiftTest(bool runOnHost) {
    const std::array<std::array<float, 3>, 3> k = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation imageTransformation(64, 48, k, dai::CameraModel::Perspective, {}, imageExtrinsics);
    std::vector<uint8_t> inputPixels(64 * 48 * 2, 0);
    constexpr uint16_t DEPTH = 2000;
    inputPixels[2 * (24 * 64 + 32)] = static_cast<uint8_t>(DEPTH);
    inputPixels[2 * (24 * 64 + 32) + 1] = static_cast<uint8_t>(DEPTH >> 8);

    for(const auto& [baseline, displacement] : {std::pair<float, int>{1.0f, 0},
                                                {-1.0f, 0},
                                                {15.3125f, 0},
                                                {-15.3125f, 0},
                                                {15.9375f, 1},
                                                {-15.9375f, -1},
                                                {31.25f, 1},
                                                {-31.25f, -1},
                                                {140.0f, 4},
                                                {-140.0f, -4},
                                                {141.25f, 5},
                                                {-141.25f, -5}}) {
        CAPTURE(baseline, displacement);
        const dai::Extrinsics depthExtrinsics(identity, {baseline, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, k, dai::CameraModel::Perspective, {}, depthExtrinsics);
        const auto aligned = alignSyntheticDepth(runOnHost, depthTransformation, imageTransformation, inputPixels);
        const auto data = aligned->getData();
        const int shiftedX = 32 + displacement;
        const int adjacentX = shiftedX + (baseline > 0 ? 1 : -1);
        for(int y = 0; y < 48; ++y) {
            for(int x = 0; x < 64; ++x) {
                const size_t offset = 2 * (y * 64 + x);
                const uint16_t actual = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
                const uint16_t expected = y == 24 && (x == shiftedX || (displacement != 0 && x == adjacentX)) ? DEPTH : 0;
                CAPTURE(x, y);
                CHECK(actual == expected);
            }
        }
    }
}
}  // namespace

TEST_CASE("Test ImageAlign only splats depth for nonzero pixel displacement on host") {
    runImageAlignZeroShiftTest(true);
}

TEST_CASE("Test ImageAlign only splats depth for nonzero pixel displacement on device") {
    runImageAlignZeroShiftTest(false);
}

namespace {
void runImageAlignSignedShiftTest(bool runOnHost) {
    const std::array<std::array<float, 3>, 3> k = {{{64.0f, 0.0f, 32.0f}, {0.0f, 64.0f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
    const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation imageTransformation(64, 48, k, dai::CameraModel::Perspective, {}, imageExtrinsics);
    std::vector<uint8_t> inputPixels(64 * 48 * 2, 0);
    constexpr uint16_t DEPTH = 2000;
    inputPixels[2 * (24 * 64 + 32)] = static_cast<uint8_t>(DEPTH);
    inputPixels[2 * (24 * 64 + 32) + 1] = static_cast<uint8_t>(DEPTH >> 8);

    for(const auto& [baseline, displacement] : {std::pair<float, int>{31.25f, 1}, {-31.25f, -1}, {140.0f, 4}, {-140.0f, -4}, {141.25f, 5}, {-141.25f, -5}}) {
        CAPTURE(baseline, displacement);
        const dai::Extrinsics depthExtrinsics(identity, {baseline, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, k, dai::CameraModel::Perspective, {}, depthExtrinsics);
        const auto aligned = alignSyntheticDepth(runOnHost, depthTransformation, imageTransformation, inputPixels);
        const auto data = aligned->getData();
        const int shiftedX = 32 + displacement;
        const int adjacentX = shiftedX + (baseline > 0 ? 1 : -1);
        for(int y = 0; y < 48; ++y) {
            for(int x = 0; x < 64; ++x) {
                const size_t offset = 2 * (y * 64 + x);
                const uint16_t actual = data[offset] | (static_cast<uint16_t>(data[offset + 1]) << 8);
                const uint16_t expected = y == 24 && (x == shiftedX || x == adjacentX) ? DEPTH : 0;
                CAPTURE(x, y);
                CHECK(actual == expected);
            }
        }
    }
}
}  // namespace

TEST_CASE("Test ImageAlign rounds signed depth shifts on host") {
    runImageAlignSignedShiftTest(true);
}

TEST_CASE("Test ImageAlign rounds signed depth shifts on device") {
    runImageAlignSignedShiftTest(false);
}

struct UnusableBoundsGeometry {
    float focalLength;
    float yawDegrees;
    std::array<float, 3> translation;
};

// Each geometry makes the expanded rectified bounds unusable: a wide lens with a large rotation, a 90 deg rotation, or a wide lens
// with the baseline turned 45 deg in depth (a broken stereo extrinsic in the EEPROM can turn the baseline like this).
const std::array<UnusableBoundsGeometry, 3> unusableBoundsGeometries = {{
    {20.0f, 40.0f, {70.0f, 0.0f, 0.0f}},
    {64.0f, 90.0f, {70.0f, 0.0f, 0.0f}},
    {20.0f, 0.0f, {50.0f, 0.0f, -50.0f}},
}};

void runImageAlignUnusableBoundsTest(bool runOnHost) {
    for(const auto& geometry : unusableBoundsGeometries) {
        CAPTURE(geometry.focalLength, geometry.yawDegrees, geometry.translation[0], geometry.translation[2]);
        const float f = geometry.focalLength;
        const std::array<std::array<float, 3>, 3> k = {{{f, 0.0f, 32.0f}, {0.0f, f, 24.0f}, {0.0f, 0.0f, 1.0f}}};
        const float angle = geometry.yawDegrees * 3.14159265f / 180.0f;
        const std::vector<std::vector<float>> rotation = {
            {std::cos(angle), 0.0f, std::sin(angle)}, {0.0f, 1.0f, 0.0f}, {-std::sin(angle), 0.0f, std::cos(angle)}};
        const std::vector<std::vector<float>> identity = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};
        const dai::Point3f translation(geometry.translation[0], geometry.translation[1], geometry.translation[2]);
        const dai::Extrinsics depthExtrinsics(rotation, translation, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::Extrinsics imageExtrinsics(identity, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
        const dai::ImgTransformation depthTransformation(64, 48, k, dai::CameraModel::Perspective, {}, depthExtrinsics);
        const dai::ImgTransformation imageTransformation(64, 48, k, dai::CameraModel::Perspective, {}, imageExtrinsics);

        // The node falls back to the input-size canvas and keeps running, instead of stopping the pipeline.
        const auto aligned = alignSyntheticDepth(runOnHost, depthTransformation, imageTransformation);
        REQUIRE(aligned->getWidth() == 64);
        REQUIRE(aligned->getHeight() == 48);
    }
}

TEST_CASE("Test ImageAlign falls back to the input canvas for unusable rectified bounds on host") {
    runImageAlignUnusableBoundsTest(true);
}

TEST_CASE("Test ImageAlign falls back to the input canvas for unusable rectified bounds on device") {
    runImageAlignUnusableBoundsTest(false);
}

// Feeds synthetic frames with hand-made ImgTransformations through ImageAlign and checks that a transformation change on
// either input is picked up at runtime: the aligned output has to follow the alignTo transformation (including its size)
// and the pixels have to change. Returning to the original transformations must reproduce the original output exactly.
void runImageAlignRuntimeTransformationTest(bool runOnHost, dai::ImgFrame::Type frameType, size_t width, size_t height) {
    // fx = width keeps the static depth plane shift (T * fx / plane) non-zero for the non-depth frame types.
    const float focalLength = static_cast<float>(width);
    const std::array<std::array<float, 3>, 3> intrinsics = {{{focalLength, 0.0f, width / 2.0f}, {0.0f, focalLength, height / 2.0f}, {0.0f, 0.0f, 1.0f}}};
    const std::vector<std::vector<float>> identityRotation = {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}};

    const dai::Extrinsics inputExtrinsics(identityRotation, {70.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::Extrinsics alignToExtrinsics(identityRotation, {0.0f, 0.0f, 0.0f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation inputTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, inputExtrinsics);
    const dai::ImgTransformation alignToTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, alignToExtrinsics);

    auto changedAlignToTransformation = alignToTransformation;
    changedAlignToTransformation.addRotation(5.0f, {width / 2.0f, height / 2.0f});
    auto changedInputTransformation = inputTransformation;
    changedInputTransformation.addRotation(-3.0f, {width / 2.0f, height / 2.0f});
    // A resolution change of the alignTo frame changes the output resolution, so pools (and the device warps) have to be re-created.
    auto halfAlignToTransformation = alignToTransformation;
    halfAlignToTransformation.addScale(0.5f, 0.5f);
    REQUIRE_FALSE(changedAlignToTransformation.isEqualTransformation(alignToTransformation));
    REQUIRE_FALSE(changedInputTransformation.isEqualTransformation(inputTransformation));
    REQUIRE(halfAlignToTransformation.getSize() == std::make_pair(width / 2, height / 2));

    // The host variant needs no device: run it host-only so it does not depend on (re)connecting to one between cases.
    dai::Pipeline pipeline(!runOnHost);
    auto align = pipeline.create<dai::node::ImageAlign>();
    align->setRunOnHost(runOnHost);
    align->input.setMaxSize(3);
    align->inputAlignTo.setMaxSize(3);
    if(frameType != dai::ImgFrame::Type::RAW16) {
        // Non-depth input: align with a static depth plane, same as the camera based tests above.
        align->initialConfig->staticDepthPlane = 0x5AB1;
    }
    auto inputQueue = align->input.createInputQueue(3, true);
    auto alignToQueue = align->inputAlignTo.createInputQueue(3, true);
    auto outputQueue = align->outputAligned.createOutputQueue(3, true);

    auto enqueue =
        [&](const dai::ImgTransformation& currentInputTransformation, const dai::ImgTransformation& currentAlignToTransformation, int64_t sequenceNum) {
            alignToQueue->send(makeRuntimeTransformationFrame(currentAlignToTransformation, dai::CameraBoardSocket::CAM_A, frameType, sequenceNum));
            inputQueue->send(makeRuntimeTransformationFrame(currentInputTransformation, dai::CameraBoardSocket::CAM_B, frameType, sequenceNum));
        };
    pipeline.start();

    auto requireAligned = [&](const std::shared_ptr<dai::ImgFrame>& aligned,
                              const dai::ImgTransformation& currentAlignToTransformation,
                              int64_t sequenceNum) {
        const auto [alignWidth, alignHeight] = currentAlignToTransformation.getSize();
        CAPTURE(sequenceNum);
        REQUIRE(aligned != nullptr);
        REQUIRE(aligned->getSequenceNum() == sequenceNum);
        REQUIRE(aligned->getInstanceNum() == static_cast<uint32_t>(dai::CameraBoardSocket::CAM_A));
        REQUIRE(aligned->getType() == frameType);
        CAPTURE(aligned->getWidth(), aligned->getHeight(), aligned->getSourceWidth(), aligned->getSourceHeight());
        CAPTURE(aligned->transformation.getSize(), aligned->transformation.getSourceSize(), aligned->transformation.isValid());
        REQUIRE(aligned->validateTransformations());
        REQUIRE(aligned->getWidth() == alignWidth);
        REQUIRE(aligned->getHeight() == alignHeight);
        REQUIRE(aligned->transformation.isAlignedTo(currentAlignToTransformation));

        const auto data = aligned->getData();
        const size_t imageSize = alignWidth * alignHeight * static_cast<size_t>(aligned->getBytesPerPixel());
        REQUIRE(data.size() >= imageSize);
        // Compare image bytes only: a pool buffer may be larger than the frame (row-aligned warp output on the device).
        std::vector<uint8_t> image(data.begin(), data.begin() + imageSize);
        REQUIRE(std::any_of(image.begin(), image.end(), [](uint8_t value) { return value != 0; }));
        return image;
    };

    int64_t sequenceNum = 0;
    auto sendAndRequireAligned = [&](const dai::ImgTransformation& currentInputTransformation,
                                     const dai::ImgTransformation& currentAlignToTransformation) {
        const auto [alignWidth, alignHeight] = currentAlignToTransformation.getSize();
        for(int attempt = 0; attempt < 10; ++attempt) {
            ++sequenceNum;
            CAPTURE(sequenceNum, attempt);
            enqueue(currentInputTransformation, currentAlignToTransformation, sequenceNum);
            auto aligned = outputQueue->get<dai::ImgFrame>();
            REQUIRE(aligned != nullptr);
            REQUIRE(aligned->getSequenceNum() == sequenceNum);
            if(aligned->getWidth() == alignWidth && aligned->getHeight() == alignHeight
               && aligned->transformation.isAlignedTo(currentAlignToTransformation)) {
                return requireAligned(aligned, currentAlignToTransformation, sequenceNum);
            }
        }
        FAIL("ImageAlign did not reconfigure to the new transformation");
        return std::vector<uint8_t>{};
    };

    const auto originalOutput = sendAndRequireAligned(inputTransformation, alignToTransformation);
    const auto changedAlignToOutput = sendAndRequireAligned(inputTransformation, changedAlignToTransformation);
    const auto changedInputOutput = sendAndRequireAligned(changedInputTransformation, changedAlignToTransformation);
    REQUIRE(changedAlignToOutput != originalOutput);
    REQUIRE(changedInputOutput != changedAlignToOutput);

    sendAndRequireAligned(inputTransformation, halfAlignToTransformation);

    // Back to the original transformations: nothing from the intermediate configurations (meshes, shift factor, pools)
    // may leak into the result, so the output must be identical to the very first one.
    const auto restoredOutput = sendAndRequireAligned(inputTransformation, alignToTransformation);
    REQUIRE(restoredOutput == originalOutput);

    pipeline.stop();
}
}  // namespace

// RAW16 (depth) is always aligned on the CPU. GRAY8 takes the hardware warp path on the device, and 640x400 is a
// resolution whose warp output buffers are row-aligned (larger than width * height), so both device code paths are covered.
TEST_CASE("Test ImageAlign runtime input transformations on host") {
    runImageAlignRuntimeTransformationTest(true, dai::ImgFrame::Type::RAW16, 64, 48);
    runImageAlignRuntimeTransformationTest(true, dai::ImgFrame::Type::GRAY8, 640, 400);
}

TEST_CASE("Test ImageAlign runtime input transformations") {
    runImageAlignRuntimeTransformationTest(false, dai::ImgFrame::Type::RAW16, 64, 48);
    runImageAlignRuntimeTransformationTest(false, dai::ImgFrame::Type::GRAY8, 640, 400);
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
    if(dai::Device().getPlatform() != dai::Platform::RVC4) {
        SKIP("ImageAlign aligns NV12 frames only on RVC4");
    }
    runImageAlignNv12ChromaTest(false);
}
