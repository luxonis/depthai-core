#include <catch2/catch_all.hpp>
#include <chrono>
#include <future>

#include "depthai/depthai.hpp"
#include "depthai/utility/CompilerWarnings.hpp"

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

    // Retrieve N messages
    constexpr size_t N = 20;
    for(size_t i = 0; i < N; ++i) {
        auto disparity = disparityQueue->get<dai::ImgFrame>();
        REQUIRE(disparity != nullptr);
        auto depth = depthQueue->get<dai::ImgFrame>();
        REQUIRE(depth != nullptr);
    }
}

TEST_CASE("A StereoDepth preset gives the same settings after each other preset") {
    using Preset = dai::node::StereoDepth::PresetMode;
    const auto presets = {
        Preset::FAST_ACCURACY, Preset::FAST_DENSITY, Preset::DEFAULT, Preset::FACE, Preset::HIGH_DETAIL, Preset::ROBOTICS, Preset::DENSITY, Preset::ACCURACY};
    dai::Pipeline p;
    const auto settingsAfter = [&](const std::vector<Preset>& calls) {
        auto stereo = p.create<dai::node::StereoDepth>();
        auto& config = *stereo->initialConfig;
        config.setDepthAlign(dai::StereoDepthConfig::AlgorithmControl::DepthAlign::CENTER);
        config.postProcessing.temporalFilter.persistencyMode = dai::filters::params::TemporalFilter::PersistencyMode::VALID_8_OUT_OF_8;
        config.postProcessing.holeFilling.invalidateDisparities = false;
        config.costAggregation.p2Config.enableAdaptive = false;
        for(const auto preset : calls) stereo->setDefaultProfilePreset(preset);
        CHECK(config.algorithmControl.depthAlign == dai::StereoDepthConfig::AlgorithmControl::DepthAlign::CENTER);
        CHECK(config.postProcessing.temporalFilter.persistencyMode == dai::filters::params::TemporalFilter::PersistencyMode::VALID_8_OUT_OF_8);
        CHECK_FALSE(config.postProcessing.holeFilling.invalidateDisparities);
        CHECK_FALSE(config.costAggregation.p2Config.enableAdaptive);
        stereo->properties.initialConfig = *stereo->initialConfig;
        return nlohmann::json(stereo->properties);
    };
    for(const auto preset : presets) {
        const auto alone = settingsAfter({preset});
        for(const auto earlier : presets) {
            CAPTURE(earlier, preset);
            CHECK(nlohmann::json::diff(alone, settingsAfter({earlier, preset})) == nlohmann::json::array());
        }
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

TEST_CASE("Test StereoDepth node CPU backend") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::DEFAULT, dai::ProcessorType::CPU);
}

TEST_CASE("Test StereoDepth node DSP backend") {
    testStereoDepthPreset(dai::node::StereoDepth::PresetMode::DEFAULT, dai::ProcessorType::DSP);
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

        // This is the line that crashes in Python
        try {
            pipeline.getDefaultDevice()->setCalibration(pipeline.getDefaultDevice()->getCalibration());
        } catch(const std::exception& e) {
            FAIL(std::string("setCalibration() threw exception: ") + e.what());
        }

        receivedFrames++;
    }

    REQUIRE(receivedFrames == kNumFrames);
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
