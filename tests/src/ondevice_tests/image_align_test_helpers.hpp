#pragma once

#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <type_traits>
#include <vector>

#include "depthai/depthai.hpp"

inline void requireInputMetadata(const dai::ImgFrame& aligned, const dai::ImgFrame& inputFrame) {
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

inline void requireAlignedFrameMetadata(const dai::ImgFrame& aligned, const dai::ImgFrame& alignToFrame) {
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

inline XLinkPlatform_t availableDevicePlatform() {
    const auto [found, deviceInfo] = dai::Device::getAnyAvailableDevice();
    REQUIRE(found);
    return deviceInfo.platform;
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
            // A small footprint survives the two nearest-neighbor remaps around the projected point.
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
            // Equivalent rectified disparity in pixels, using the same baseline for both depths.
            const float baseline = std::hypot(geometry[1], geometry[2]);
            const float disparityProjected = fx * baseline / targetPoint[2];
            const float disparityAligned = fx * baseline / closestDepth;
            const float disparityDifference = disparityProjected - disparityAligned;
            CAPTURE(disparityProjected, disparityAligned, disparityDifference);
            REQUIRE(std::abs(disparityDifference) <= 0.2f);
        }
    }
}

inline void requireAlignRebuildsAfterNonFrameMessage(bool runOnHost) {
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
    // The reference runs a fresh pipeline on the same placement, so only the map rebuild is under test.
    const auto expected = alignSyntheticDepth<dai::node::Align>(runOnHost, secondSource, targetTransform, pixels);

    dai::Pipeline pipeline(!runOnHost);
    auto align = pipeline.create<dai::node::Align>();
    align->setRunOnHost(runOnHost);
    auto sources = align->input.createInputQueue();
    auto targets = align->inputAlignTo.createInputQueue();
    auto outputs = align->outputAligned.createOutputQueue();
    pipeline.start();
    // Align waits for an alignTo message per input message.
    const auto sendTarget = [&] {
        targets->send(makeRuntimeTransformationFrame(targetTransform, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, 0));
    };
    sendTarget();
    sources->send(depthFrame(firstSource, 0));
    REQUIRE(outputs->get<dai::ImgFrame>() != nullptr);
    // The non-frame message carries the new calibration but does not rebuild the depth maps itself.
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

struct SyntheticAlignmentCase {
    int width, height;
    float yaw, baseline, axialTranslation;
};

inline void requireSyntheticPixels(const dai::ImgFrame& expected, const dai::ImgFrame& actual, const dai::ImgFrame* source = nullptr) {
    const auto reference = expected.getData(), data = actual.getData();
    const size_t bpp = static_cast<size_t>(expected.getBytesPerPixel());
    const int width = expected.getWidth(), height = expected.getHeight();
    REQUIRE(actual.getWidth() == expected.getWidth());
    REQUIRE(actual.getHeight() == expected.getHeight());
    REQUIRE(actual.getType() == expected.getType());
    const auto depthAt = [bpp](const auto& pixels, size_t stride, int x, int y) {
        const size_t offset = y * stride + x * bpp;
        return uint16_t(pixels[offset] | (bpp == 2 ? uint16_t(pixels[offset + 1]) << 8 : 0));
    };
    size_t mismatches = 0, unmatched = 0;
    int firstX = 0, firstY = 0;
    uint16_t firstExpected = 0, firstActual = 0;
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            const uint16_t wanted = depthAt(reference, expected.getStride(), x, y), got = depthAt(data, actual.getStride(), x, y);
            if(wanted == got) continue;
            if(mismatches++ == 0) {
                firstX = x;
                firstY = y;
                firstExpected = wanted;
                firstActual = got;
            }
            if(!source) continue;
            // Bound the expensive independent projection check if a regression changes many pixels.
            if(mismatches > size_t(width) * height / 10000) {
                CAPTURE(mismatches, firstX, firstY, firstExpected, firstActual);
                FAIL("RAW16 agreement fell below 99.99 percent");
            }
            // Validate both possible winners against independently projected input points.
            const auto input = source->getData();
            const auto sourceK = source->transformation.getIntrinsicMatrix();
            const auto targetK = expected.transformation.getIntrinsicMatrix();
            const auto rotation = source->transformation.getRotationMatrixTo(expected.transformation);
            const auto translation = source->transformation.getTranslationVectorTo(expected.transformation, false, dai::LengthUnit::MILLIMETER);
            const float rayX = (x - targetK[0][2]) / targetK[0][0];
            const float rayY = (y - targetK[1][2]) / targetK[1][1];
            // Intersect the output ray with each candidate's source-Z plane. Comparing
            // Z at the projected source ray would penalize the allowed pixel displacement.
            const float normalDotRay = rotation[0][2] * rayX + rotation[1][2] * rayY + rotation[2][2];
            const float normalDotTranslation = rotation[0][2] * translation[0] + rotation[1][2] * translation[1] + rotation[2][2] * translation[2];
            if(!std::isfinite(normalDotRay) || normalDotRay <= 1e-6f) {
                ++unmatched;
                continue;
            }
            bool foundExpected = wanted == 0, foundActual = got == 0;
            for(unsigned int v = 0; v < source->getHeight() && (!foundExpected || !foundActual); ++v) {
                for(unsigned int u = 0; u < source->getWidth() && (!foundExpected || !foundActual); ++u) {
                    const float z = depthAt(input, source->getStride(), u, v);
                    if(z == 0) continue;
                    const float px = (u - sourceK[0][2]) * z / sourceK[0][0];
                    const float py = (v - sourceK[1][2]) * z / sourceK[1][1];
                    const float targetZ = rotation[2][0] * px + rotation[2][1] * py + rotation[2][2] * z + translation[2];
                    if(targetZ <= 0) continue;
                    const float targetX = rotation[0][0] * px + rotation[0][1] * py + rotation[0][2] * z + translation[0];
                    const float targetY = rotation[1][0] * px + rotation[1][1] * py + rotation[1][2] * z + translation[1];
                    const float dx = targetK[0][0] * targetX / targetZ + targetK[0][2] - x;
                    const float dy = targetK[1][1] * targetY / targetZ + targetK[1][2] - y;
                    if(dx * dx + dy * dy > 4.0f) continue;
                    const float outputRayZ = (z + normalDotTranslation) / normalDotRay;
                    if(!(outputRayZ >= 0.5f && outputRayZ < 65535.5f)) continue;
                    foundExpected |= std::abs(outputRayZ - wanted) <= 3.0f;
                    foundActual |= std::abs(outputRayZ - got) <= 3.0f;
                }
            }
            if(!foundExpected || !foundActual) ++unmatched;
        }
    }
    CAPTURE(mismatches, unmatched, firstX, firstY, firstExpected, firstActual);
    // Different float rounding can change which depth wins an occlusion. Require
    // >=99.99% exact pixels and independently valid 3D projections for both winners.
    REQUIRE(unmatched == 0);
    REQUIRE(mismatches <= (source ? size_t(width) * height / 10000 : 0));
}

struct SyntheticAlignmentFrame {
    std::shared_ptr<dai::ImgFrame> input, output;
};

std::vector<SyntheticAlignmentFrame> runSyntheticBackendSequence(bool runOnHost, dai::Backend backend, bool hardwareRemaps) {
    struct BackendLog {
        std::mutex mutex;
        std::condition_variable changed;
        std::vector<std::string> paths;
    };
    std::vector<SyntheticAlignmentFrame> result;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    std::vector<SyntheticAlignmentCase> geometries = {{640, 400, 0, 75, 0}, {1280, 800, 0, -75, 0}};
    // RVC2 hardware remaps are checked against independent projected points for rotations;
    // exact host/device pixel equality here uses unrotated maps on that platform.
    if(!hardwareRemaps) {
        geometries.push_back({320, 240, 10, 75, 50});
        geometries.push_back({320, 240, -7, -75, -30});
    }
    for(const auto& geometry : geometries) {
        auto log = std::make_shared<BackendLog>();
        dai::Pipeline pipeline(!runOnHost);
        bool deviceHasGpu = false;
        if(!runOnHost && !hardwareRemaps) {
            const auto device = pipeline.getDefaultDevice();
            deviceHasGpu = device->hasGPU();
            device->setLogLevel(dai::LogLevel::DEBUG);
            device->setLogOutputLevel(dai::LogLevel::WARN);
            // Test contract: the device ImageAlign node logs "ImageAlign processing <t> ms, backend <cpu|gpu>"
            // at DEBUG level once per frame, and this callback takes the last word as the backend used.
            // Rewording that log line in firmware (device ImageAlign.cpp) breaks this test.
            device->addLogCallback([log](const dai::LogMessage& message) {
                if(message.payload.find("ImageAlign processing ") == std::string::npos) return;
                std::lock_guard<std::mutex> lock(log->mutex);
                log->paths.push_back(message.payload.substr(message.payload.rfind(' ') + 1));
                log->changed.notify_all();
            });
        }
        auto align = pipeline.create<dai::node::ImageAlign>();
        align->setRunOnHost(runOnHost);
        align->setBackend(backend);
        align->inputConfig.setWaitForMessage(true);
        auto sources = align->input.createInputQueue();
        auto targets = align->inputAlignTo.createInputQueue();
        auto configs = align->inputConfig.createInputQueue();
        auto outputs = align->outputAligned.createOutputQueue();
        pipeline.start();
        std::vector<std::string> expectedPaths;
        const int width = geometry.width, height = geometry.height;
        const float angle = geometry.yaw * 3.14159265358979323846f / 180.0f;
        const std::vector<std::vector<float>> rotation = {{std::cos(angle), 0, std::sin(angle)}, {0, 1, 0}, {-std::sin(angle), 0, std::cos(angle)}};
        const std::array<std::array<float, 3>, 3> k = {{{float(width), 0, (width - 1) / 2.0f}, {0, float(width), (height - 1) / 2.0f}, {0, 0, 1}}};
        const dai::ImgTransformation sourceTransform(
            width,
            height,
            k,
            dai::CameraModel::Perspective,
            {},
            dai::Extrinsics(rotation, {geometry.baseline, 0, geometry.axialTranslation}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
        const dai::ImgTransformation targetTransform(width,
                                                     height,
                                                     k,
                                                     dai::CameraModel::Perspective,
                                                     {},
                                                     dai::Extrinsics(identity, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER));
        std::shared_ptr<dai::ImgFrame> contiguous;
        // Return to the same input after each fallback to catch stale stride/plane/type caches.
        for(int frame = 0; frame < 8; ++frame) {
            const bool gray = frame == 5, empty = frame == 7;
            const int padding = frame >= 1 && frame <= 3 ? 8 : 0;
            const int plane = frame == 2 ? 1000 : (gray ? 1500 : 0);
            CAPTURE(runOnHost, backend, width, height, geometry.yaw, geometry.baseline, frame, padding, plane);
            auto source = makeRuntimeTransformationFrame(
                sourceTransform, dai::CameraBoardSocket::CAM_B, gray ? dai::ImgFrame::Type::GRAY8 : dai::ImgFrame::Type::RAW16, result.size());
            source->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(1)));
            source->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::seconds(2)));
            source->setTimestampSystem(std::chrono::system_clock::time_point(std::chrono::seconds(3)));
            const int bytesPerPixel = gray ? 1 : 2;
            const int stride = (width + padding) * bytesPerPixel;
            source->setStride(stride);
            std::vector<uint8_t> pixels(height * stride, 0xff);
            for(int y = 0; y < height; ++y) {
                for(int x = 0; x < width; ++x) {
                    uint16_t depth = 300 + (x * 157 + y * 263) % 9701;
                    if(x % 5 == 0 && y % 7 == 0) depth = 0;
                    if(x % 3 == 0 && y % 11 == 0) depth = 65535;
                    if(empty) depth = 0;
                    pixels[y * stride + x * bytesPerPixel] = static_cast<uint8_t>(depth);
                    if(!gray) pixels[y * stride + x * 2 + 1] = static_cast<uint8_t>(depth >> 8);
                }
            }
            source->setData(std::move(pixels));
            const auto target = makeRuntimeTransformationFrame(targetTransform, dai::CameraBoardSocket::CAM_A, dai::ImgFrame::Type::GRAY8, result.size());
            auto config = std::make_shared<dai::ImageAlignConfig>();
            config->staticDepthPlane = plane;
            configs->send(config);
            if(frame == 0) targets->send(target);
            sources->send(source);
            bool timedOut = false;
            const auto output = outputs->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(output != nullptr);
            requireInputMetadata(*output, *source);
            requireAlignedFrameMetadata(*output, *target);
            REQUIRE(output->transformation.isAlignedTo(targetTransform));
            const auto data = output->getData();
            REQUIRE(data.size() >= output->getStride() * height);
            size_t nonzero = 0;
            for(int y = 0; y < height; ++y) {
                const auto row = data.begin() + y * output->getStride();
                nonzero += std::count_if(row, row + width * bytesPerPixel, [](uint8_t value) { return value != 0; });
            }
            if(empty)
                REQUIRE(nonzero == 0);
            else
                REQUIRE(nonzero > size_t(width * height / 4));
            if(frame == 0) contiguous = output;
            if(frame == 1 || frame == 3 || frame == 4 || frame == 6) {
                requireSyntheticPixels(
                    *contiguous,
                    *output,
                    !runOnHost && !hardwareRemaps && backend == dai::Backend::GPU && deviceHasGpu && (frame == 1 || frame == 3) ? source.get() : nullptr);
            }
            result.push_back({source, output});
            // GPU falls back to CPU on devices without one (e.g. OAK-4-PRO-W).
            const bool gpu = backend == dai::Backend::GPU && deviceHasGpu && !gray && plane == 0 && padding == 0;
            expectedPaths.push_back(gpu ? "gpu" : "cpu");
        }
        if(!runOnHost && !hardwareRemaps) {
            std::unique_lock<std::mutex> lock(log->mutex);
            REQUIRE(log->changed.wait_for(lock, std::chrono::seconds(5), [&] { return log->paths.size() >= expectedPaths.size(); }));
            REQUIRE(log->paths == expectedPaths);
        }
        REQUIRE(align->getBackend() == backend);
        pipeline.stop();
    }
    return result;
}

inline void requireSyntheticBackendParity(bool runOnHost, const std::vector<dai::Backend>& backends) {
    const bool rvc2 = !runOnHost && availableDevicePlatform() == X_LINK_MYRIAD_X;
    const auto reference = runSyntheticBackendSequence(true, dai::Backend::CPU, rvc2);
    for(auto backend : backends) {
        CAPTURE(runOnHost, backend);
        const auto actual = runSyntheticBackendSequence(runOnHost, backend, rvc2);
        REQUIRE(actual.size() == reference.size());
        for(size_t frame = 0; frame < actual.size(); ++frame) {
            CAPTURE(frame);
            REQUIRE(actual[frame].output->getType() == reference[frame].output->getType());
            REQUIRE(actual[frame].output->getWidth() == reference[frame].output->getWidth());
            REQUIRE(actual[frame].output->getHeight() == reference[frame].output->getHeight());
            // Hardware grayscale interpolation is not numerically identical to OpenCV.
            // Metadata and the subsequent return to RAW16 are checked above for RVC2.
            if(rvc2 && actual[frame].output->getType() != dai::ImgFrame::Type::RAW16) continue;
            requireSyntheticPixels(
                *reference[frame].output,
                *actual[frame].output,
                !runOnHost && !rvc2 && frame % 8 != 2 && actual[frame].output->getType() == dai::ImgFrame::Type::RAW16 ? actual[frame].input.get() : nullptr);
        }
    }
}
