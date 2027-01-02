#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <future>
#include <mutex>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "stereo_depth_host_frames.hpp"

namespace {
std::vector<std::uint8_t> identityMesh(int width, int height, int step) {
    std::vector<float> points;
    for(int y = 0; y <= height; y += step) {
        for(int x = 0; x <= width; x += step) {
            points.push_back(static_cast<float>(y));
            points.push_back(static_cast<float>(x));
        }
    }
    const auto* bytes = reinterpret_cast<const std::uint8_t*>(points.data());
    return {bytes, bytes + points.size() * sizeof(float)};
}

std::shared_ptr<dai::node::StereoDepth> stereoWithMesh(dai::Pipeline& p, int meshStep, int stereoMeshStep) {
    auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));
    const auto mesh = identityMesh(640, 400, meshStep);
    stereo->loadMeshData(mesh, mesh);
    stereo->setMeshStep(stereoMeshStep, stereoMeshStep);
    stereo->setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::RECTIFIED_LEFT);
    return stereo;
}
}  // namespace

void testStereoDepthPreset(dai::node::StereoDepth::PresetMode preset, dai::ProcessorType backend = dai::ProcessorType::CPU) {
    dai::Pipeline p;
    auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));

    stereo->setDefaultProfilePreset(preset);
    stereo->initialConfig->setFiltersComputeBackend(backend);

    auto disparityQueue = stereo->disparity.createOutputQueue();
    auto depthQueue = stereo->depth.createOutputQueue();

    p.start();

    constexpr size_t N = 20;
    for(size_t i = 0; i < N; ++i) {
        auto disparity = disparityQueue->get<dai::ImgFrame>();
        REQUIRE(disparity != nullptr);
        auto depth = depthQueue->get<dai::ImgFrame>();
        REQUIRE(depth != nullptr);
    }
}

TEST_CASE("Test StereoDepth node ACCURACY preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::ACCURACY);
}

TEST_CASE("Test StereoDepth node DENSITY preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::DENSITY);
}

TEST_CASE("Test StereoDepth node DEFAULT preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::DEFAULT);
}

TEST_CASE("Test StereoDepth node FACE preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::FACE);
}

TEST_CASE("Test StereoDepth node HIGH_DETAIL preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::HIGH_DETAIL);
}

TEST_CASE("Test StereoDepth node ROBOTICS preset") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::ROBOTICS);
}

TEST_CASE("Test StereoDepth node DSP backend") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::DEFAULT, dai::ProcessorType::DSP);
}

TEST_CASE("StereoDepth applies a depth unit of a runtime config") {
    const auto backend = GENERATE(dai::ProcessorType::CPU, dai::ProcessorType::DSP);
    stereo_host_frames::HostStereo host;
    host.stereo->initialConfig->setFiltersComputeBackend(backend);
    host.start();
    const auto pair = stereo_host_frames::shiftedPair(12, 32, 0x2468ACE1u);
    const auto millimeters = stereo_host_frames::values(*host.send(pair).depth);
    auto config = *host.stereo->initialConfig;
    config.setDepthUnit(dai::DepthUnit::CENTIMETER);
    const auto centimeters = stereo_host_frames::values(
        *host.apply(config, pair, [](const dai::StereoDepthConfig& c) { return c.algorithmControl.depthUnit == dai::DepthUnit::CENTIMETER; }).depth);
    host.stop();

    REQUIRE(millimeters.size() == centimeters.size());
    std::size_t valid = 0;
    for(std::size_t i = 0; i < millimeters.size(); ++i) {
        if(millimeters[i] == 0) continue;
        ++valid;
        INFO("pixel " << i << ": " << millimeters[i] << " mm, " << centimeters[i] << " cm");
        REQUIRE(std::abs(millimeters[i] / 10.0 - centimeters[i]) <= 1.0);
    }
    CHECK(valid > millimeters.size() / 4);
}

TEST_CASE("Test StereoDepth node DSP backend matches CPU with extended disparity, LRC, and SW confidence thresholding") {
    constexpr int width = 640;
    constexpr int height = 400;
    constexpr float focal = 450.0f;
    constexpr float baselineCm = 7.5f;

    dai::CalibrationHandler cal;
    const std::vector<std::vector<float>> identity = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const std::vector<std::vector<float>> k = {{focal, 0, width / 2.0f}, {0, focal, height / 2.0f}, {0, 0, 1}};
    for(const auto socket : {dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C}) {
        cal.setCameraIntrinsics(socket, k, width, height);
        cal.setDistortionCoefficients(socket, std::vector<float>(14, 0.0f));
        cal.setCameraType(socket, dai::CameraModel::Perspective);
    }
    cal.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, identity, {-baselineCm, 0, 0}, {-baselineCm, 0, 0});
    cal.setStereoLeft(dai::CameraBoardSocket::CAM_B, identity);
    cal.setStereoRight(dai::CameraBoardSocket::CAM_C, identity);

    std::vector<std::uint8_t> leftPixels(static_cast<size_t>(width) * static_cast<size_t>(height), 0);
    std::vector<std::uint8_t> rightPixels(static_cast<size_t>(width) * static_cast<size_t>(height), 0);
    std::uint32_t seed = 0x2468ACE1u;
    for(auto& px : leftPixels) {
        seed ^= seed << 13;
        seed ^= seed >> 17;
        seed ^= seed << 5;
        px = static_cast<std::uint8_t>(seed);
    }
    for(int y = 0; y < height; ++y) {
        for(int x = 12; x < width; ++x) {
            rightPixels[static_cast<size_t>(y) * width + static_cast<size_t>(x - 12)] = leftPixels[static_cast<size_t>(y) * width + static_cast<size_t>(x)];
        }
    }
    for(int y = 100; y < 300; ++y) {
        for(int x = 160; x < 440; ++x) {
            rightPixels[static_cast<size_t>(y) * width + static_cast<size_t>(x - 32)] = leftPixels[static_cast<size_t>(y) * width + static_cast<size_t>(x)];
        }
    }

    const std::array<std::array<float, 3>, 3> kMat = {{{focal, 0.0f, width / 2.0f}, {0.0f, focal, height / 2.0f}, {0.0f, 0.0f, 1.0f}}};
    auto makeInputFrame = [&](dai::CameraBoardSocket socket, const std::vector<std::uint8_t>& pixels, int64_t seq) {
        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setType(dai::ImgFrame::Type::GRAY8);
        frame->setWidth(width);
        frame->setHeight(height);
        frame->setStride(width);
        frame->setInstanceNum(static_cast<unsigned>(socket));
        frame->setTransformation(dai::ImgTransformation(width, height, kMat));
        auto padded = pixels;
        padded.resize(static_cast<size_t>(width) * static_cast<size_t>(((height + 31) / 32) * 32), 0);
        frame->setData(std::move(padded));
        frame->setSequenceNum(seq);
        frame->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(seq)));
        return frame;
    };

    auto runBackend = [&](dai::ProcessorType backend, bool& sawDspError) {
        dai::Pipeline p;
        if(p.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
            SKIP("RVC4-only Hexagon DSP stereo backend test");
        }
        p.setCalibrationData(cal);

        struct LogState {
            std::mutex mtx;
            std::vector<std::string> dspErrors;
        };
        auto logState = std::make_shared<LogState>();
        auto device = p.getDefaultDevice();
        device->setLogLevel(dai::LogLevel::WARN);
        device->addLogCallback([logState](dai::LogMessage msg) {
            if(msg.payload.find("DSP:") != std::string::npos) {
                std::lock_guard<std::mutex> lock(logState->mtx);
                logState->dspErrors.push_back(msg.payload);
            }
        });

        auto stereo = p.create<dai::node::StereoDepth>();
        stereo->setExtendedDisparity(true);
        stereo->setLeftRightCheck(true);
        stereo->initialConfig->algorithmControl.enableSwLeftRightCheck = true;
        stereo->initialConfig->costMatching.enableSwConfidenceThresholding = true;
        stereo->initialConfig->setConfidenceThreshold(200);
        stereo->initialConfig->setFiltersComputeBackend(backend);
        auto& post = stereo->initialConfig->postProcessing;
        post.median = dai::StereoDepthConfig::MedianFilter::MEDIAN_OFF;
        post.holeFilling.enable = false;
        post.adaptiveMedianFilter.enable = false;
        post.spatialFilter.enable = false;
        post.temporalFilter.enable = false;
        post.speckleFilter.enable = false;

        auto leftQueue = stereo->left.createInputQueue();
        auto rightQueue = stereo->right.createInputQueue();
        auto disparityQueue = stereo->disparity.createOutputQueue();
        auto depthQueue = stereo->depth.createOutputQueue();

        p.start();
        std::vector<std::uint8_t> dispBytes;
        std::vector<std::uint8_t> depthBytes;
        for(int seq = 1; seq <= 3; ++seq) {
            leftQueue->send(makeInputFrame(dai::CameraBoardSocket::CAM_B, leftPixels, seq));
            rightQueue->send(makeInputFrame(dai::CameraBoardSocket::CAM_C, rightPixels, seq));
            bool timedOut = false;
            auto disparity = disparityQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(disparity != nullptr);
            auto depth = depthQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(depth != nullptr);
            const auto dSpan = disparity->getData();
            const auto zSpan = depth->getData();
            dispBytes.assign(dSpan.begin(), dSpan.end());
            depthBytes.assign(zSpan.begin(), zSpan.end());
        }
        p.stop();
        p.wait();

        std::lock_guard<std::mutex> lock(logState->mtx);
        sawDspError = !logState->dspErrors.empty();
        return std::make_pair(dispBytes, depthBytes);
    };

    bool cpuSawDspError = false;
    bool dspSawDspError = false;
    const auto [cpuDisp, cpuDepth] = runBackend(dai::ProcessorType::CPU, cpuSawDspError);
    const auto [dspDisp, dspDepth] = runBackend(dai::ProcessorType::DSP, dspSawDspError);

    REQUIRE_FALSE(dspSawDspError);
    REQUIRE(dspDisp.size() == cpuDisp.size());
    REQUIRE(dspDepth.size() == cpuDepth.size());
    REQUIRE_FALSE(dspDepth.empty());

    size_t nonZeroDepth = 0;
    size_t depthMismatches = 0;
    const size_t numPixels = dspDepth.size() / sizeof(std::uint16_t);
    for(size_t i = 0; i < numPixels; ++i) {
        std::uint16_t cpuVal = 0;
        std::uint16_t dspVal = 0;
        std::memcpy(&cpuVal, cpuDepth.data() + i * sizeof(std::uint16_t), sizeof(std::uint16_t));
        std::memcpy(&dspVal, dspDepth.data() + i * sizeof(std::uint16_t), sizeof(std::uint16_t));
        if(cpuVal > 0) ++nonZeroDepth;
        if(cpuVal != dspVal) ++depthMismatches;
    }
    REQUIRE(nonZeroDepth > 0);
    CHECK(depthMismatches == 0);
    CHECK(dspDisp == cpuDisp);
}

TEST_CASE("StereoDepth running while repeatedly setting calibration does not crash device") {
    dai::Pipeline pipeline;

    auto monoLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto monoRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    auto monoLeftOut = monoLeft->requestFullResolutionOutput();
    auto monoRightOut = monoRight->requestFullResolutionOutput();

    auto stereo = pipeline.create<dai::node::StereoDepth>();
    monoLeftOut->link(stereo->left);
    monoRightOut->link(stereo->right);

    auto syncedLeftQueue = stereo->syncedLeft.createOutputQueue();
    auto disparityQueue = stereo->disparity.createOutputQueue();

    pipeline.start();

    constexpr int kNumFrames = 20;
    int receivedFrames = 0;

    for(int i = 0; i < kNumFrames; ++i) {
        if(!pipeline.isRunning()) {
        }

        std::shared_ptr<dai::ImgFrame> leftFrame;
        auto disparity = disparityQueue->get<dai::ImgFrame>();
        try {
            leftFrame = syncedLeftQueue->get<dai::ImgFrame>();
        } catch(const std::exception& e) {
            FAIL(std::string("Failed to get syncedLeft frame: ") + e.what());
        }

        REQUIRE(leftFrame != nullptr);

        try {
            pipeline.getDefaultDevice()->setCalibration(pipeline.getDefaultDevice()->getCalibration());
        } catch(const std::exception& e) {
            FAIL(std::string("setCalibration() threw exception: ") + e.what());
        }

        receivedFrames++;
    }

    REQUIRE(receivedFrames == kNumFrames);
}
TEST_CASE("StereoDepth of a vertical pair keeps its output size after a calibration update") {
    const auto cal = stereo_host_frames::calibration({0.0f, -7.5f, 0.0f});
    stereo_host_frames::HostStereo host(cal);
    host.start();
    const auto pair = stereo_host_frames::shiftedPair(0, 0, 0x2468ACE1u);
    const auto first = host.send(pair);
    REQUIRE(first.rectifiedLeft->getWidth() == static_cast<unsigned>(stereo_host_frames::height));
    REQUIRE(first.rectifiedLeft->getHeight() == static_cast<unsigned>(stereo_host_frames::width));
    host.pipeline.getDefaultDevice()->setCalibration(cal);
    for(int i = 0; i < 5; ++i) {
        const auto out = host.send(pair);
        CHECK(out.rectifiedLeft->getWidth() == first.rectifiedLeft->getWidth());
        CHECK(out.rectifiedLeft->getHeight() == first.rectifiedLeft->getHeight());
        CHECK(out.disparity->getWidth() == first.disparity->getWidth());
        CHECK(out.disparity->getHeight() == first.disparity->getHeight());
    }
    host.stop();
}

TEST_CASE("StereoDepth mesh that does not match the input size and step fails the pipeline build") {
    dai::Pipeline p;
    auto stereo = stereoWithMesh(p, 16, 32);
    REQUIRE_THROWS_WITH(stereo->setMeshStep(0, 16), Catch::Matchers::ContainsSubstring("got width 0, height 16"));
    REQUIRE_THROWS(stereo->setMeshStep(16, 65536));
    REQUIRE_THROWS(stereo->setMeshStep(65536, 16));
    REQUIRE_THROWS_WITH(p.build(),
                        Catch::Matchers::ContainsSubstring("Mesh size 8528 does not match the 640x400 input with mesh step 32x32: expected 2184 bytes."));
}

TEST_CASE("StereoDepth mesh made for the transposed size fails the build of a horizontal pair") {
    dai::Pipeline p;
    auto stereo = stereoWithMesh(p, 16, 16);
    const std::vector<std::uint8_t> transposed((400 / 32 + 1) * (640 / 16 + 1) * 2 * sizeof(float));
    stereo->loadMeshData(transposed, transposed);
    stereo->setMeshStep(32, 16);
    REQUIRE_THROWS_WITH(p.build(),
                        Catch::Matchers::ContainsSubstring("Mesh size 4264 does not match the 640x400 input with mesh step 32x16: expected 4368 bytes."));
}

TEST_CASE("StereoDepth mesh that does not match the input runs when the device ignores the mesh") {
    dai::Pipeline p;
    auto stereo = stereoWithMesh(p, 16, 32);
    if(p.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) {
        stereo->setRectification(false);
    } else {
        stereo->useHomographyRectification(true);
    }
    auto depthQueue = stereo->depth.createOutputQueue();
    p.start();
    for(int i = 0; i < 10; ++i) {
        REQUIRE(depthQueue->get<dai::ImgFrame>() != nullptr);
    }
}

TEST_CASE("StereoDepth mesh that matches the input size and step runs") {
    dai::Pipeline p;
    auto depthQueue = stereoWithMesh(p, 16, 16)->depth.createOutputQueue();
    p.start();
    for(int i = 0; i < 10; ++i) {
        REQUIRE(depthQueue->get<dai::ImgFrame>() != nullptr);
    }
}

TEST_CASE("StereoDepth closes its threads when the pipeline stops on the device") {
    std::promise<void> threadsClosed;
    dai::Pipeline p;
    auto device = p.getDefaultDevice();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Reads the threads of the RVC4 firmware");
    auto left = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = p.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = p.create<dai::node::StereoDepth>()->build(*left->requestOutput(std::make_pair(640, 400)), *right->requestOutput(std::make_pair(640, 400)));
    auto script = p.create<dai::node::Script>();
    script->inputs["in"].setBlocking(true);
    script->inputs["in"].setMaxSize(1);
    stereo->disparity.link(script->inputs["in"]);
    script->setScript(R"(
import os, time
node.inputs['in'].get()
time.sleep(1)
nodeThread = min(int(t) for t in os.listdir('/proc/self/task') if open(f'/proc/self/task/{t}/comm').read().startswith('StereoDepth('))
node.stopPipeline()
while os.path.exists(f'/proc/self/task/{nodeThread}'): time.sleep(0.1)
node.warn('THREADS CLOSED')
)");
    device->addLogCallback([&](const dai::LogMessage& message) {
        if(message.payload == "THREADS CLOSED") threadsClosed.set_value();
    });
    p.build();
    REQUIRE(device->startPipeline(p));
    REQUIRE(threadsClosed.get_future().wait_for(std::chrono::seconds(30)) == std::future_status::ready);
}
