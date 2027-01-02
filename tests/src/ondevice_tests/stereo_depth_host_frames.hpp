#pragma once

#include <array>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

#include "depthai/depthai.hpp"

namespace stereo_host_frames {

constexpr int width = 640;
constexpr int height = 400;
constexpr float focal = 450.0f;

inline dai::CalibrationHandler calibration(const std::vector<float>& translation = {-7.5f, 0.0f, 0.0f}) {
    dai::CalibrationHandler cal;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const std::vector<std::vector<float>> k = {{focal, 0, width / 2.0f}, {0, focal, height / 2.0f}, {0, 0, 1}};
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        cal.setCameraIntrinsics(socket, k, width, height);
        cal.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
        cal.setCameraType(socket, dai::CameraModel::Perspective);
    }
    cal.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, identity, translation, translation);
    cal.setStereoLeft(dai::CameraBoardSocket::CAM_B, identity);
    cal.setStereoRight(dai::CameraBoardSocket::CAM_C, identity);
    return cal;
}

struct Pair {
    std::vector<std::uint8_t> left, right;
};

inline Pair shiftedPair(int shift, int boxShift, std::uint32_t seed) {
    Pair pair{std::vector<std::uint8_t>(static_cast<std::size_t>(width) * height), std::vector<std::uint8_t>(static_cast<std::size_t>(width) * height, 0)};
    for(auto& px : pair.left) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        px = static_cast<std::uint8_t>(seed);
    }
    const auto at = [](int x, int y) { return static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x); };
    for(int y = 0; y < height; ++y)
        for(int x = shift; x < width; ++x) pair.right[at(x - shift, y)] = pair.left[at(x, y)];
    for(int y = 100; y < 300; ++y)
        for(int x = 160; x < 440; ++x) pair.right[at(x - boxShift, y)] = pair.left[at(x, y)];
    return pair;
}

inline std::shared_ptr<dai::ImgFrame> frame(dai::CameraBoardSocket socket, const std::vector<std::uint8_t>& pixels, std::int64_t seq) {
    const std::array<std::array<float, 3>, 3> k = {{{focal, 0.0f, width / 2.0f}, {0.0f, focal, height / 2.0f}, {0.0f, 0.0f, 1.0f}}};
    auto f = std::make_shared<dai::ImgFrame>();
    f->setType(dai::ImgFrame::Type::GRAY8);
    f->setWidth(width);
    f->setHeight(height);
    f->setStride(width);
    f->setInstanceNum(static_cast<unsigned>(socket));
    f->setTransformation(dai::ImgTransformation(width, height, k));
    auto padded = pixels;
    padded.resize(static_cast<std::size_t>(width) * height * 2, 0);
    f->setData(std::move(padded));
    f->setSequenceNum(seq);
    f->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(seq)));
    return f;
}

inline std::vector<std::uint16_t> values(const dai::ImgFrame& f) {
    std::vector<std::uint16_t> v(static_cast<std::size_t>(f.getWidth()) * f.getHeight());
    const auto data = f.getData();
    REQUIRE(data.size() >= v.size() * sizeof(std::uint16_t));
    std::memcpy(v.data(), data.data(), v.size() * sizeof(std::uint16_t));
    return v;
}

class HostStereo {
   public:
    explicit HostStereo(const dai::CalibrationHandler& cal = calibration()) {
        if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
            SKIP("The test feeds StereoDepth of RVC4 with host frames");
        }
        pipeline.setCalibrationData(cal);
        stereo = pipeline.create<dai::node::StereoDepth>();
        auto& post = stereo->initialConfig->postProcessing;
        post.median = dai::StereoDepthConfig::MedianFilter::MEDIAN_OFF;
        post.spatialFilter.enable = false;
        post.temporalFilter.enable = false;
        post.speckleFilter.enable = false;
        post.decimationFilter.decimationFactor = 1;
    }

    void start() {
        leftQueue = stereo->left.createInputQueue();
        rightQueue = stereo->right.createInputQueue();
        configQueue = stereo->inputConfig.createInputQueue();
        disparityQueue = stereo->disparity.createOutputQueue();
        depthQueue = stereo->depth.createOutputQueue();
        configOutQueue = stereo->outConfig.createOutputQueue();
        rectifiedLeftQueue = stereo->rectifiedLeft.createOutputQueue();
        pipeline.start();
    }

    struct Output {
        std::shared_ptr<dai::ImgFrame> disparity, depth, rectifiedLeft;
        std::shared_ptr<dai::StereoDepthConfig> config;
    };

    Output send(const Pair& pair) {
        ++seq;
        leftQueue->send(frame(dai::CameraBoardSocket::CAM_B, pair.left, seq));
        rightQueue->send(frame(dai::CameraBoardSocket::CAM_C, pair.right, seq));
        Output out;
        out.disparity = next<dai::ImgFrame>(disparityQueue);
        out.depth = next<dai::ImgFrame>(depthQueue);
        out.rectifiedLeft = next<dai::ImgFrame>(rectifiedLeftQueue);
        out.config = next<dai::StereoDepthConfig>(configOutQueue);
        return out;
    }

    Output apply(const dai::StereoDepthConfig& config, const Pair& pair, const std::function<bool(const dai::StereoDepthConfig&)>& applied) {
        configQueue->send(std::make_shared<dai::StereoDepthConfig>(config));
        for(int tries = 0; tries < 10; ++tries) {
            auto out = send(pair);
            if(applied(*out.config)) return out;
        }
        FAIL("StereoDepth did not apply the runtime config");
        return {};
    }

    void stop() {
        pipeline.stop();
        pipeline.wait();
    }

    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::StereoDepth> stereo;

   private:
    template <typename T>
    static std::shared_ptr<T> next(const std::shared_ptr<dai::MessageQueue>& queue) {
        bool timedOut = false;
        auto msg = queue->get<T>(std::chrono::seconds(15), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(msg != nullptr);
        return msg;
    }

    std::int64_t seq = 0;
    std::shared_ptr<dai::InputQueue> leftQueue, rightQueue, configQueue;
    std::shared_ptr<dai::MessageQueue> disparityQueue, depthQueue, configOutQueue, rectifiedLeftQueue;
};

}  // namespace stereo_host_frames
