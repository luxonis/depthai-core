#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstring>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <variant>

#include "depthai/beta/node/ToFStereoFusion.hpp"
#include "depthai/capabilities/ImgFrameCapability.hpp"
#include "depthai/common/DeviceModelZoo.hpp"
#include "depthai/depthai.hpp"
#include "depthai/device/Platform.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/pipeline/node/Depth.hpp"
#include "depthai/pipeline/node/NeuralAssistedStereo.hpp"
#include "depthai/pipeline/node/NeuralDepth.hpp"
#include "depthai/pipeline/node/ToF.hpp"
#include "utility/CameraFeatures.hpp"

using namespace dai;

namespace dai::node {

struct DepthTestAccess {
    static std::pair<Depth::Algorithm, Depth::Config> selectBackend(std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                                                    float targetFps,
                                                                    const std::vector<Depth::Algorithm>& supportedAlgorithms,
                                                                    const std::vector<DeviceModelZoo>& modelFilter = {},
                                                                    bool strict = false,
                                                                    bool allowAnyNeuralSize = false) {
        const auto selection = Depth::selectBackend(Platform::RVC4, resolution, targetFps, supportedAlgorithms, modelFilter, strict, allowAnyNeuralSize);
        return {selection.algorithm, selection.config};
    }
};

}  // namespace dai::node

namespace {

bool cameraInDepthSubtree(const node::Depth& depth, const std::shared_ptr<node::Camera>& cam) {
    for(const auto& n : depth.getAllNodes()) {
        if(n.get() == cam.get()) {
            return true;
        }
    }
    return false;
}

int countStereoCamerasInDepthSubtree(const node::Depth& depth, const StereoPair& pair) {
    int count = 0;
    for(const auto& n : depth.getAllNodes()) {
        if(std::strcmp(n->getName(), node::Camera::NAME) != 0) {
            continue;
        }
        const auto cam = std::static_pointer_cast<node::Camera>(n);
        if(cam->getBoardSocket() == pair.left || cam->getBoardSocket() == pair.right) {
            ++count;
        }
    }
    return count;
}

bool deviceSupportsGpuStereo(const std::shared_ptr<Device>& device) {
    if(device == nullptr) {
        return false;
    }
    return device->isGpuStereoSupported() && !device->getStereoPairs().empty();
}

bool deviceReportsTofSensor(const std::shared_ptr<Device>& device) {
    if(device == nullptr) {
        return false;
    }
    for(const auto& cf : device->getConnectedCameraFeatures()) {
        for(const auto t : cf.supportedTypes) {
            if(t == CameraSensorType::TOF) {
                return true;
            }
        }
    }
    return false;
}

/** Depth wires exactly one direct child for the active algorithm (not nested internals). */
void requireDepthSingleBackendChild(const node::Depth& depth, const char* expectedNodeName) {
    const auto& children = depth.getNodeMap();
    REQUIRE(children.size() == 1);
    const auto& child = children[0];
    // DeviceNodeGroup composites (NAS, ToF) report getName() as "DeviceNodeGroup".
    if(std::strcmp(expectedNodeName, "NeuralAssistedStereo") == 0) {
        REQUIRE(std::dynamic_pointer_cast<node::NeuralAssistedStereo>(child) != nullptr);
        return;
    }
    if(std::strcmp(expectedNodeName, "ToF") == 0) {
        REQUIRE(std::dynamic_pointer_cast<node::ToF>(child) != nullptr);
        return;
    }
    if(std::strcmp(expectedNodeName, "ToFStereoFusion") == 0) {
        REQUIRE(std::dynamic_pointer_cast<beta::node::ToFStereoFusion>(child) != nullptr);
        return;
    }
    REQUIRE(std::strcmp(child->getName(), expectedNodeName) == 0);
}

XLinkPlatform_t availableDevicePlatform() {
    const auto [found, deviceInfo] = Device::getAnyAvailableDevice();
    REQUIRE(found);
    return deviceInfo.platform;
}

void skipUnlessRvc4Device() {
    if(availableDevicePlatform() != X_LINK_RVC4) {
        SKIP("Skipping Depth test: not RVC4.");
    }
}

std::shared_ptr<Device> requireDefaultDevice(Pipeline& pipeline) {
    auto device = pipeline.getDefaultDevice();
    if(device == nullptr) {
        SKIP("Skipping Depth test: no device connected.");
    }
    return device;
}

StereoPair requireFirstStereoPairForTest(const std::shared_ptr<Device>& device) {
    const auto pairs = device->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Skipping Depth test: device has no stereo pair.");
    }
    return pairs[0];
}

void requireDepthAutoBackend(const node::Depth& depth, Platform platform, bool hasTofSensor) {
    if(platform == Platform::RVC4) {
        switch(depth.getResolvedAlgorithm()) {
            case node::Depth::Algorithm::TOF:
                requireDepthSingleBackendChild(depth, "ToF");
                break;
            case node::Depth::Algorithm::NEURAL:
                requireDepthSingleBackendChild(depth, "NeuralDepth");
                break;
            case node::Depth::Algorithm::NEURAL_ASSISTED_STEREO:
                requireDepthSingleBackendChild(depth, "NeuralAssistedStereo");
                break;
            case node::Depth::Algorithm::GPU_STEREO:
                requireDepthSingleBackendChild(depth, "GPUStereo");
                break;
            case node::Depth::Algorithm::STEREO:
                requireDepthSingleBackendChild(depth, "StereoDepth");
                break;
            default:
                FAIL("Depth AUTO on RVC4 resolved to an unexpected backend.");
        }
    } else if(platform == Platform::RVC2 && hasTofSensor) {
        requireDepthSingleBackendChild(depth, "ToF");
    } else {
        requireDepthSingleBackendChild(depth, "StereoDepth");
    }
}

/** Stops the pipeline on scope exit if a prior start() left it running. */
struct PipelineStopGuard {
    Pipeline& pipeline;
    explicit PipelineStopGuard(Pipeline& p) : pipeline(p) {}
    ~PipelineStopGuard() {
        if(pipeline.isRunning()) {
            pipeline.stop();
        }
    }
    PipelineStopGuard(const PipelineStopGuard&) = delete;
    PipelineStopGuard& operator=(const PipelineStopGuard&) = delete;
};

void startPipelineAndRequireFirstFrames(Pipeline& pipeline, const std::shared_ptr<node::Depth>& depth) {
    PipelineStopGuard guard(pipeline);

    auto depthQueue = depth->depth().createOutputQueue();
    auto confidenceQueue = depth->confidence().createOutputQueue();

    pipeline.start();

    // Full-resolution StereoDepth on RVC2/RVC3 can take longer to deliver the first frame.
    constexpr auto kFirstDepthFrameTimeout = std::chrono::seconds(60);

    bool timedOut = false;
    auto depthFrame = depthQueue->get<dai::ImgFrame>(kFirstDepthFrameTimeout, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(depthFrame != nullptr);

    timedOut = false;
    auto confidenceFrame = confidenceQueue->get<dai::ImgFrame>(std::chrono::seconds(15), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(confidenceFrame != nullptr);
}

constexpr std::pair<uint32_t, uint32_t> kUserStereoSensorResolution{1280, 800};
constexpr float kUserStereoFps = 30.0f;
constexpr float kDepthStereoFps = 15.0f;
constexpr auto kStreamFrameTimeout = std::chrono::seconds(30);
constexpr auto kDepthFrameTimeout = std::chrono::seconds(45);
constexpr auto kFpsMeasureWindow = std::chrono::milliseconds(3000);
constexpr float kMinFpsMeasureSeconds = 0.5f;

void skipUnlessUserStereoDepthScenario(const std::shared_ptr<Device>& device) {
    if(device->getPlatform() == Platform::RVC2 && deviceReportsTofSensor(device)) {
        SKIP("Skipping Depth user-camera test: RVC2 AUTO selects ToF, not user stereo cameras.");
    }
    (void)requireFirstStereoPairForTest(device);
    if(device->getPlatform() == Platform::RVC4 && !device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth user-camera test: device does not support NeuralDepth.");
    }
}

// The cameras must be built with the same fps as the depth node.
// This is because if the cameras were prebuilt with an fps above 15 when switching down to 15fps there is high chance for them to have different phase.
// This phase shift in turn causes the sync node to try and sync them and fail, leading to a frame never being sent and the test failing due to a timeout.
// The issue lies in how cameras are synced when switching fps and not in the sync node.
std::pair<std::shared_ptr<node::Camera>, std::shared_ptr<node::Camera>> buildUserStereoCamerasOrSkip(Pipeline& pipeline,
                                                                                                     const StereoPair& pair,
                                                                                                     float requestedOutputFps) {
    try {
        auto leftCam = pipeline.create<node::Camera>()->build(pair.left, kUserStereoSensorResolution, requestedOutputFps);
        auto rightCam = pipeline.create<node::Camera>()->build(pair.right, kUserStereoSensorResolution, requestedOutputFps);
        return {leftCam, rightCam};
    } catch(const std::exception& ex) {
        SKIP(std::string("Skipping Depth user-camera test: cannot build stereo cameras at 1280x800@") + std::to_string(requestedOutputFps) + ": " + ex.what());
    }
    return {{}, {}};  // unreachable (SKIP throws)
}

std::shared_ptr<ImgFrame> requireStreamFrame(const std::shared_ptr<MessageQueue>& queue, std::chrono::seconds timeout) {
    REQUIRE(queue != nullptr);
    bool timedOut = false;
    auto frame = queue->get<ImgFrame>(timeout, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(frame != nullptr);
    return frame;
}

void drainStreamQueue(const std::shared_ptr<MessageQueue>& queue) {
    REQUIRE(queue != nullptr);
    for(int i = 0; i < 512; ++i) {
        bool timedOut = false;
        auto frame = queue->get<ImgFrame>(std::chrono::milliseconds(1), timedOut);
        if(timedOut || frame == nullptr) {
            break;
        }
    }
}

/** Host-side receive rate over a short window (no BenchmarkIn / sustained pipeline run). */
float measureReceiveFps(const std::shared_ptr<MessageQueue>& queue, std::chrono::milliseconds window) {
    REQUIRE(queue != nullptr);
    drainStreamQueue(queue);

    const auto deadline = std::chrono::steady_clock::now() + window;
    size_t frameCount = 0;
    std::chrono::steady_clock::time_point firstTs;
    std::chrono::steady_clock::time_point lastTs;

    while(std::chrono::steady_clock::now() < deadline) {
        bool timedOut = false;
        auto frame = queue->get<ImgFrame>(std::chrono::milliseconds(200), timedOut);
        if(timedOut || frame == nullptr) {
            continue;
        }
        const auto now = std::chrono::steady_clock::now();
        if(frameCount == 0) {
            firstTs = now;
        }
        lastTs = now;
        ++frameCount;
    }

    if(frameCount < 2) {
        return 0.f;
    }
    const auto seconds = std::chrono::duration<float>(lastTs - firstTs).count();
    if(seconds < kMinFpsMeasureSeconds) {
        return 0.f;
    }
    return static_cast<float>(frameCount - 1) / seconds;
}

void requireReceiveFpsInRange(const std::shared_ptr<MessageQueue>& queue, float minFps, float maxFps, std::chrono::milliseconds window = kFpsMeasureWindow) {
    const float fps = measureReceiveFps(queue, window);
    REQUIRE(fps >= minFps);
    REQUIRE(fps <= maxFps);
}

TEST_CASE("ToFStereoFusion: FPS configures neural depth and ToF subnodes", "[fusion-control]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 15.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 15.f);
    auto fusion = pipeline.create<beta::node::ToFStereoFusion>();
    for(const float fps : {0.f, -1.f, std::numeric_limits<float>::infinity(), std::numeric_limits<float>::quiet_NaN()}) {
        REQUIRE_THROWS_WITH(fusion->build(left, right, fps), "ToFStereoFusion FPS must be finite and positive");
    }
    REQUIRE_THROWS_WITH(fusion->build(left, right, 16.f), "ToFStereoFusion camera FPS must not be below fusion FPS");
    left->properties.fps = CameraProperties::AUTO;
    right->properties.fps = CameraProperties::AUTO;
    fusion->build(left, right, 15.f);
    auto depthQueue = fusion->depth.createOutputQueue(4, false);
    auto confidenceQueue = fusion->confidence.createOutputQueue(4, false);
    auto neuralQueue = fusion->neuralDepth->depth.createOutputQueue(4, false);
    auto tofQueue = fusion->tof->depth.createOutputQueue(4, false);
    PipelineStopGuard guard(pipeline);
    pipeline.start();
    REQUIRE_FALSE(requireStreamFrame(depthQueue, kDepthFrameTimeout)->getData().empty());
    REQUIRE_FALSE(requireStreamFrame(confidenceQueue, kDepthFrameTimeout)->getData().empty());
    requireReceiveFpsInRange(neuralQueue, 12.f, 18.f);
    requireReceiveFpsInRange(tofQueue, 12.f, 18.f);
    requireReceiveFpsInRange(depthQueue, 12.f, 18.f);
}

struct UserDepthCameraSetup {
    std::shared_ptr<node::Camera> leftCam;
    std::shared_ptr<node::Camera> rightCam;
    std::shared_ptr<MessageQueue> userFrameQueue;
    std::shared_ptr<MessageQueue> depthFrameQueue;
    std::shared_ptr<node::Depth> depth;
};

UserDepthCameraSetup wireUserStereoCamerasAndDepth(Pipeline& pipeline, const StereoPair& pair, std::optional<float> depthRequestedFps, bool userPreviewStream) {
    UserDepthCameraSetup setup;
    float requestedOutputFps = kUserStereoFps;
    if(depthRequestedFps.has_value()) requestedOutputFps = *depthRequestedFps;

    std::tie(setup.leftCam, setup.rightCam) = buildUserStereoCamerasOrSkip(pipeline, pair, requestedOutputFps);

    if(userPreviewStream) {
        auto* userLeftOut = setup.leftCam->requestOutput(kUserStereoSensorResolution, std::nullopt, ImgResizeMode::CROP, requestedOutputFps);
        REQUIRE(userLeftOut != nullptr);
        setup.userFrameQueue = userLeftOut->createOutputQueue();
    }

    setup.depth = pipeline.create<node::Depth>();
    if(depthRequestedFps.has_value()) {
        setup.depth->build(*depthRequestedFps);
    }

    setup.depthFrameQueue = setup.depth->depth().createOutputQueue();

    return setup;
}

void requireUserAndDepthFrameSizes(const std::shared_ptr<Device>& device,
                                   const std::shared_ptr<node::Depth>& depth,
                                   const std::shared_ptr<ImgFrame>& userFrame,
                                   const std::shared_ptr<ImgFrame>& depthFrame) {
    REQUIRE(userFrame->getWidth() == static_cast<int>(kUserStereoSensorResolution.first));
    REQUIRE(userFrame->getHeight() == static_cast<int>(kUserStereoSensorResolution.second));

    if(device->getPlatform() == Platform::RVC4) {
        const auto resolved = depth->getResolvedAlgorithm();
        if(resolved == node::Depth::Algorithm::NEURAL) {
            const auto [expectedW, expectedH] = node::NeuralDepth::getInputSize(std::get<DeviceModelZoo>(depth->getResolvedConfig()));
            requireDepthSingleBackendChild(*depth, "NeuralDepth");
            REQUIRE(depth->hasRectifiedOutputs());
            const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralDepth>(depth->getNodeMap().front());
            REQUIRE(rectifiedBackend != nullptr);
            REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
            REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
            REQUIRE((depthFrame->getWidth() != static_cast<int>(kUserStereoSensorResolution.first)
                     || depthFrame->getHeight() != static_cast<int>(kUserStereoSensorResolution.second)));
            REQUIRE(depthFrame->getWidth() == expectedW);
            REQUIRE(depthFrame->getHeight() == expectedH);
        } else if(resolved == node::Depth::Algorithm::NEURAL_ASSISTED_STEREO) {
            requireDepthSingleBackendChild(*depth, "NeuralAssistedStereo");
            REQUIRE(depth->hasRectifiedOutputs());
            const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralAssistedStereo>(depth->getNodeMap().front());
            REQUIRE(rectifiedBackend != nullptr);
            REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
            REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
            REQUIRE(depthFrame->getWidth() > 0);
            REQUIRE(depthFrame->getHeight() > 0);
        } else {
            const char* backendName = resolved == node::Depth::Algorithm::GPU_STEREO ? "GPUStereo" : "StereoDepth";
            requireDepthSingleBackendChild(*depth, backendName);
            REQUIRE(depthFrame->getWidth() > 0);
            REQUIRE(depthFrame->getHeight() > 0);
        }
    } else {
        requireDepthSingleBackendChild(*depth, "StereoDepth");
        // StereoDepth preserves the size of its pre-built camera inputs.
        REQUIRE(depthFrame->getWidth() == static_cast<int>(kUserStereoSensorResolution.first));
        REQUIRE(depthFrame->getHeight() == static_cast<int>(kUserStereoSensorResolution.second));
    }
}

void runUserCameraDepthTest(Pipeline& pipeline,
                            const std::shared_ptr<Device>& device,
                            const StereoPair& pair,
                            std::optional<float> depthRequestedFps,
                            bool checkFrameSizes,
                            bool userPreviewStream) {
    PipelineStopGuard guard(pipeline);
    const auto platform = device->getPlatform();
    const auto hasTofSensor = deviceReportsTofSensor(device);
    auto setup = wireUserStereoCamerasAndDepth(pipeline, pair, depthRequestedFps, userPreviewStream);

    REQUIRE_FALSE(cameraInDepthSubtree(*setup.depth, setup.leftCam));
    REQUIRE_FALSE(cameraInDepthSubtree(*setup.depth, setup.rightCam));
    REQUIRE(countStereoCamerasInDepthSubtree(*setup.depth, pair) == 0);

    pipeline.build();
    pipeline.start();

    if(userPreviewStream) {
        REQUIRE(setup.userFrameQueue != nullptr);
        auto userFrame = requireStreamFrame(setup.userFrameQueue, kStreamFrameTimeout);
        auto depthFrame = requireStreamFrame(setup.depthFrameQueue, kDepthFrameTimeout);

        if(checkFrameSizes) {
            requireUserAndDepthFrameSizes(device, setup.depth, userFrame, depthFrame);
        } else {
            // Host queue rates are only meaningful for the user mono stream; depth queues can burst after start.
            float requestedOutputFps = kUserStereoFps;
            if(depthRequestedFps.has_value()) requestedOutputFps = *depthRequestedFps;

            requireReceiveFpsInRange(setup.userFrameQueue, requestedOutputFps * 0.5f, requestedOutputFps * 1.5f);
            if(depthRequestedFps.has_value()) {
                (void)requireStreamFrame(setup.depthFrameQueue, kDepthFrameTimeout);
            }
        }
    } else {
        (void)requireStreamFrame(setup.depthFrameQueue, kDepthFrameTimeout);
        if(depthRequestedFps.has_value()) {
            (void)requireStreamFrame(setup.depthFrameQueue, kDepthFrameTimeout);
        }
    }

    requireDepthAutoBackend(*setup.depth, platform, hasTofSensor);
}

}  // namespace

TEST_CASE("Depth: host-only pipeline cannot create node") {
    Pipeline pipeline(false);
    REQUIRE(pipeline.getDefaultDevice() == nullptr);
    REQUIRE_THROWS_AS(pipeline.create<node::Depth>(), std::runtime_error);
}

TEST_CASE("Depth: selected stereo pair is used by every stereo backend", "[stereo-pair]") {
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    const auto pairs = device->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Requires a device with a stereo pair.");
    }
    auto supported = node::Depth::getSupportedAlgorithms(device);
    supported.erase(std::remove(supported.begin(), supported.end(), node::Depth::Algorithm::TOF), supported.end());
    if(device->getPlatform() != Platform::RVC2 || !deviceReportsTofSensor(device)) {
        supported.push_back(node::Depth::Algorithm::AUTO);
    }
    const auto algorithm = GENERATE_COPY(Catch::Generators::from_range(supported));
    // Exercise a non-default pair whenever the device offers more than one.
    const auto pair = pairs.back();
    const auto depth = pipeline.create<node::Depth>()->build(algorithm, 15.f, std::make_pair(640u, 400u));
    depth->setStereoPair(pair);
    REQUIRE_FALSE(depth->getResolvedStereoPair().has_value());
    REQUIRE_NOTHROW((void)depth->depth());
    const auto resolved = depth->getResolvedStereoPair();
    REQUIRE(resolved.has_value());
    REQUIRE(resolved->left == pair.left);
    REQUIRE(resolved->right == pair.right);
    REQUIRE(resolved->baseline == pair.baseline);
    REQUIRE(resolved->isVertical == pair.isVertical);
    std::set<CameraBoardSocket> cameraSockets;
    for(const auto& node : pipeline.getAllNodes()) {
        if(const auto camera = std::dynamic_pointer_cast<node::Camera>(node)) {
            cameraSockets.insert(camera->getBoardSocket());
        }
    }
    REQUIRE(cameraSockets.count(pair.left) == 1);
    REQUIRE(cameraSockets.count(pair.right) == 1);
    if(algorithm != node::Depth::Algorithm::TOF_STEREO_FUSION) {
        REQUIRE(cameraSockets.size() == 2);
    }
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    REQUIRE_THROWS_WITH(depth->setStereoPair(pairs.front()), Catch::Matchers::ContainsSubstring("before the graph is wired"));
    REQUIRE_THROWS_WITH(depth->setStereoPair(std::nullopt), Catch::Matchers::ContainsSubstring("before the graph is wired"));
}

TEST_CASE("Depth: AUTO selects backend by platform and sensors") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    const auto platform = device->getPlatform();
    const auto hasTofSensor = deviceReportsTofSensor(device);
    if(!hasTofSensor) {
        (void)requireFirstStereoPairForTest(device);
    }

    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));

    requireDepthAutoBackend(*depth, platform, hasTofSensor);
}

TEST_CASE("Depth: explicit STEREO on RVC4 uses StereoDepth") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Skipping Depth test: not RVC4.");
    }
    (void)requireFirstStereoPairForTest(device);

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    requireDepthSingleBackendChild(*depth, "StereoDepth");
}

TEST_CASE("Depth: fusion streams depth and confidence continuously", "[fusion]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    auto depth = pipeline.create<node::Depth>();
    float expectedFps = 30.f;
    SECTION("explicit fusion") {
        depth->build(node::Depth::Algorithm::TOF_STEREO_FUSION);
    }
    SECTION("explicit empty config at 15 FPS") {
        expectedFps = 15.f;
        depth->build(node::Depth::Algorithm::TOF_STEREO_FUSION, std::monostate{}, 15.f);
    }
    SECTION("infer 15 FPS from prebuilt cameras without output requests") {
        expectedFps = 15.f;
        const auto pair = requireFirstStereoPairForTest(device);
        pipeline.create<node::Camera>()->build(pair.left, std::nullopt, expectedFps);
        pipeline.create<node::Camera>()->build(pair.right, std::nullopt, expectedFps);
        depth->build(node::Depth::Algorithm::TOF_STEREO_FUSION);
    }
    auto depthQueue = depth->depth().createOutputQueue(4, false);
    auto confidenceQueue = depth->confidence().createOutputQueue(4, false);
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::TOF_STEREO_FUSION);
    requireDepthSingleBackendChild(*depth, "ToFStereoFusion");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<dai::beta::node::ToFStereoFusion>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->neuralDepth->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->neuralDepth->rectification->output2);
    PipelineStopGuard guard(pipeline);
    pipeline.start();
    auto previousDepth = requireStreamFrame(depthQueue, kDepthFrameTimeout);
    auto previousConfidence = requireStreamFrame(confidenceQueue, kStreamFrameTimeout);
    const auto firstDepthTimestamp = previousDepth->getTimestamp();
    const auto firstConfidenceTimestamp = previousConfidence->getTimestamp();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    size_t frames = 0;
    while(std::chrono::steady_clock::now() < deadline) {
        auto frame = requireStreamFrame(depthQueue, std::chrono::seconds(5));
        auto confidence = requireStreamFrame(confidenceQueue, std::chrono::seconds(5));
        REQUIRE(frame->getWidth() > 0);
        REQUIRE(frame->getHeight() > 0);
        REQUIRE(frame->getWidth() == previousDepth->getWidth());
        REQUIRE(frame->getHeight() == previousDepth->getHeight());
        REQUIRE(confidence->getWidth() == frame->getWidth());
        REQUIRE(confidence->getHeight() == frame->getHeight());
        REQUIRE_FALSE(frame->getData().empty());
        REQUIRE_FALSE(confidence->getData().empty());
        REQUIRE(frame->getTimestamp() > previousDepth->getTimestamp());
        REQUIRE(confidence->getTimestamp() > previousConfidence->getTimestamp());
        previousDepth = frame;
        previousConfidence = confidence;
        ++frames;
    }
    INFO("Received " << frames << " depth/confidence frames over 10 seconds");
    REQUIRE(frames >= 10);
    const auto depthFps = frames / std::chrono::duration<double>(previousDepth->getTimestamp() - firstDepthTimestamp).count();
    const auto confidenceFps = frames / std::chrono::duration<double>(previousConfidence->getTimestamp() - firstConfidenceTimestamp).count();
    INFO("Expected " << expectedFps << " FPS; depth=" << depthFps << ", confidence=" << confidenceFps);
    REQUIRE(depthFps >= expectedFps * 0.7f);
    REQUIRE(depthFps <= expectedFps * 1.3f);
    REQUIRE(confidenceFps >= expectedFps * 0.7f);
    REQUIRE(confidenceFps <= expectedFps * 1.3f);
}

TEST_CASE("Depth: explicit NEURAL wires NeuralDepth when device supports it") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(!device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth test: device does not support NeuralDepth.");
    }
    (void)requireFirstStereoPairForTest(device);

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    requireDepthSingleBackendChild(*depth, "NeuralDepth");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralDepth>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
}

using ProcessingSize = std::pair<uint32_t, uint32_t>;

// Depth's processing size for a pinned FPS without a requested size: the default full-FOV camera mode.
std::optional<ProcessingSize> defaultStereoModeForTest(const std::shared_ptr<Device>& device, const StereoPair& pair) {
    std::optional<ProcessingSize> leftMode, rightMode;
    for(const auto& feature : device->getConnectedCameraFeatures()) {
        if(feature.socket == pair.left) leftMode = utility::findDefaultFullResolutionSize(feature);
        if(feature.socket == pair.right) rightMode = utility::findDefaultFullResolutionSize(feature);
    }
    if(!leftMode || !rightMode) return std::nullopt;
    return ProcessingSize{std::min(leftMode->first, rightMode->first), std::min(leftMode->second, rightMode->second)};
}

TEST_CASE("Depth: NEURAL takes unscaled gray camera frames when the sensor has the shape of the network input") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(!device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth test: device does not support NeuralDepth.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left);
    const auto sensorSize = defaultStereoModeForTest(device, pair);
    if(!sensorSize) SKIP("Requires bounded full-FOV camera modes.");
    const auto [sensorWidth, sensorHeight] = *sensorSize;
    const auto [modelWidth, modelHeight] = node::NeuralDepth::getInputSize(DeviceModelZoo::NEURAL_DEPTH_480X300);
    if(sensorWidth * modelHeight != sensorHeight * modelWidth) {
        SKIP("Skipping Depth test: the stereo cameras do not have the shape of the network input.");
    }

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL, node::Depth::Config{DeviceModelZoo::NEURAL_DEPTH_480X300});
    auto depthQueue = depth->depth().createOutputQueue();
    auto rectifiedQueue = depth->rectifiedLeft().createOutputQueue();
    pipeline.start();

    REQUIRE(left->getMaxRequestedWidth() == sensorWidth);
    REQUIRE(left->getMaxRequestedHeight() == sensorHeight);
    for(const auto& frame : {requireStreamFrame(depthQueue, kDepthFrameTimeout), requireStreamFrame(rectifiedQueue, kDepthFrameTimeout)}) {
        REQUIRE(frame->getWidth() == static_cast<uint32_t>(modelWidth));
        REQUIRE(frame->getHeight() == static_cast<uint32_t>(modelHeight));
    }
}

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO wires NeuralAssistedStereo on RVC4") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Skipping Depth test: not RVC4.");
    }
    if(!device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth test: device does not support NeuralDepth.");
    }
    (void)requireFirstStereoPairForTest(device);

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    REQUIRE(std::holds_alternative<std::monostate>(depth->getResolvedConfig()));
    requireDepthSingleBackendChild(*depth, "NeuralAssistedStereo");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralAssistedStereo>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
}

namespace {
constexpr DeviceModelZoo NAS_NEURAL_DEPTH_MODELS[] = {
    DeviceModelZoo::NEURAL_DEPTH_1248X780,
    DeviceModelZoo::NEURAL_DEPTH_1056X660,
    DeviceModelZoo::NEURAL_DEPTH_960X600,
    DeviceModelZoo::NEURAL_DEPTH_864X540,
    DeviceModelZoo::NEURAL_DEPTH_768X480,
    DeviceModelZoo::NEURAL_DEPTH_576X360,
    DeviceModelZoo::NEURAL_DEPTH_480X300,
    DeviceModelZoo::NEURAL_DEPTH_384X240,
    DeviceModelZoo::NEURAL_DEPTH_288X180,
    DeviceModelZoo::NEURAL_DEPTH_192X120,
};

bool isNasNeuralDepthModel(DeviceModelZoo model) {
    return std::find(std::begin(NAS_NEURAL_DEPTH_MODELS), std::end(NAS_NEURAL_DEPTH_MODELS), model) != std::end(NAS_NEURAL_DEPTH_MODELS);
}

std::shared_ptr<Device> requireNasDevice(Pipeline& pipeline) {
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Skipping Depth test: NAS is RVC4-only.");
    }
    if(!device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth test: device does not support NeuralDepth.");
    }
    (void)requireFirstStereoPairForTest(device);
    return device;
}
}  // namespace

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO streams each supported model at default FPS and default and small camera sizes") {
    skipUnlessRvc4Device();
    const auto model = GENERATE(Catch::Generators::from_range([] {
        // Release the probe device before the streaming pipeline connects.
        Pipeline probe;
        auto device = requireNasDevice(probe);
        const auto supportedModels = device->getSupportedDeviceModels();
        std::vector<DeviceModelZoo> models;
        std::copy_if(supportedModels.begin(), supportedModels.end(), std::back_inserter(models), isNasNeuralDepthModel);
        if(models.empty()) {
            SKIP("Skipping Depth test: device reports no NeuralDepth models.");
        }
        return models;
    }()));
    const bool requestSmallSize = GENERATE(false, true);
    CAPTURE(static_cast<int>(model), requestSmallSize);
    const auto size = requestSmallSize ? std::make_optional(std::pair<uint32_t, uint32_t>{640, 400}) : std::nullopt;

    Pipeline pipeline;
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, node::Depth::Config{model}, std::nullopt, size);
    PipelineStopGuard guard(pipeline);
    auto depthQueue = depth->depth().createOutputQueue();
    requireDepthSingleBackendChild(*depth, "NeuralAssistedStereo");
    REQUIRE(depth->getResolvedConfig() == node::Depth::Config{model});
    pipeline.start();
    auto frame = requireStreamFrame(depthQueue, std::chrono::seconds(60));
    for(int i = 0; i < 10; ++i) {  // a model slower than the cameras stops NAS after the first frames
        frame = requireStreamFrame(depthQueue, kStreamFrameTimeout);
    }
    const auto [modelWidth, modelHeight] = node::NeuralDepth::getInputSize(model);
    REQUIRE(frame->getWidth() >= static_cast<uint32_t>(modelWidth));
    REQUIRE(frame->getHeight() >= static_cast<uint32_t>(modelHeight));
    REQUIRE(frame->getWidth() % 128 == 0);
}

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO aligns requested and pre-existing camera widths to 128") {
    skipUnlessRvc4Device();
    const bool preexistingCameras = GENERATE(false, true);
    CAPTURE(preexistingCameras);
    Pipeline pipeline;
    auto device = requireNasDevice(pipeline);
    // 960x600 must become 1024x640, whether given to Depth or inherited from existing outputs.
    constexpr std::pair<uint32_t, uint32_t> REQUESTED_SIZE{960, 600};
    std::vector<std::shared_ptr<MessageQueue>> cameraQueues;
    if(preexistingCameras) {
        const auto pair = requireFirstStereoPairForTest(device);
        for(const auto socket : {pair.left, pair.right}) {
            auto camera = pipeline.create<node::Camera>()->build(socket, std::nullopt, kDepthStereoFps);
            auto* output = camera->requestOutput(REQUESTED_SIZE, std::nullopt, ImgResizeMode::CROP, kDepthStereoFps);
            REQUIRE(output != nullptr);
            cameraQueues.push_back(output->createOutputQueue(1, false));
        }
    }
    // With an explicit FPS, Depth does not take its size from existing outputs.
    const auto size = preexistingCameras ? std::nullopt : std::make_optional(REQUESTED_SIZE);
    const auto fps = preexistingCameras ? std::nullopt : std::make_optional(kDepthStereoFps);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, fps, size);
    PipelineStopGuard guard(pipeline);
    auto depthQueue = depth->depth().createOutputQueue();
    pipeline.start();
    const auto frame = requireStreamFrame(depthQueue, kStreamFrameTimeout);
    REQUIRE(frame->getWidth() == 1024);
    REQUIRE(frame->getHeight() == 640);
}

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO keeps the requested FPS for heights that are not a multiple of 4") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    requireNasDevice(pipeline);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, 30.f, std::make_pair(640u, 401u));
    PipelineStopGuard guard(pipeline);
    auto depthQueue = depth->depth().createOutputQueue();
    pipeline.start();
    REQUIRE(requireStreamFrame(depthQueue, std::chrono::seconds(60))->getHeight() == 404);
    requireReceiveFpsInRange(depthQueue, 20.f, 40.f);
}

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO lowers user cameras without an FPS to the model limit") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireNasDevice(pipeline);
    const auto supportedModels = device->getSupportedDeviceModels();
    if(std::find(supportedModels.begin(), supportedModels.end(), DeviceModelZoo::NEURAL_DEPTH_1248X780) == supportedModels.end()) {
        SKIP("Skipping Depth test: device does not support NEURAL_DEPTH_1248X780.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    std::vector<std::shared_ptr<MessageQueue>> cameraQueues;
    for(const auto socket : {pair.left, pair.right}) {
        auto* output = pipeline.create<node::Camera>()->build(socket)->requestOutput({640, 400});
        REQUIRE(output != nullptr);
        cameraQueues.push_back(output->createOutputQueue(1, false));
    }
    auto depth =
        pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, node::Depth::Config{DeviceModelZoo::NEURAL_DEPTH_1248X780});
    PipelineStopGuard guard(pipeline);
    auto depthQueue = depth->depth().createOutputQueue();
    pipeline.start();
    for(int i = 0; i < 10; ++i) {
        requireStreamFrame(depthQueue, i == 0 ? std::chrono::seconds(60) : kStreamFrameTimeout);
    }
}

TEST_CASE("Depth: TOF algorithm wires ToF backend when ToF sensor present") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(!deviceReportsTofSensor(device)) {
        SKIP("Skipping Depth test: no ToF sensor reported.");
    }

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    requireDepthSingleBackendChild(*depth, "ToF");
}

TEST_CASE("Depth: GPU_STEREO wires GPUStereo on RVC4 when build and device allow") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Skipping Depth test: not RVC4.");
    }
    (void)requireFirstStereoPairForTest(device);
    if(!deviceSupportsGpuStereo(device)) {
        SKIP("Skipping GPU_STEREO positive test: device->isGpuStereoSupported() returned false.");
    }

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::GPU_STEREO);
    try {
        (void)&depth->depth();
        (void)&depth->confidence();
    } catch(const std::exception& ex) {
        SKIP(std::string("Skipping GPU_STEREO positive test: ") + ex.what());
    }
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    requireDepthSingleBackendChild(*depth, "GPUStereo");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto backend = std::dynamic_pointer_cast<node::GPUStereo>(depth->getNodeMap().front());
    REQUIRE(backend != nullptr);
    REQUIRE(backend->rectification != nullptr);
    auto& rectification = *backend->rectification;
    REQUIRE(&depth->rectifiedLeft() == &rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectification->output2);
}

TEST_CASE("Depth: user stereo cameras keep 30 FPS with AUTO and no build(fps)") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    skipUnlessUserStereoDepthScenario(device);
    const auto pair = requireFirstStereoPairForTest(device);

    REQUIRE_NOTHROW(runUserCameraDepthTest(pipeline, device, pair, std::nullopt, false, true));
}

TEST_CASE("Depth: user preview and depth share the same build(fps) on pre-built cameras") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    skipUnlessUserStereoDepthScenario(device);
    const auto pair = requireFirstStereoPairForTest(device);

    // A separate user preview stream and a lower Depth.build(fps) on the same Camera currently desyncs
    // on device (dual-rate outputs). Match the preview rate until Camera supports mixed output FPS.
    REQUIRE_NOTHROW(runUserCameraDepthTest(pipeline, device, pair, kUserStereoFps, false, true));
}

TEST_CASE("Depth: pre-built user stereo cameras with depth build(fps) at 15 FPS") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    skipUnlessUserStereoDepthScenario(device);
    const auto pair = requireFirstStereoPairForTest(device);

    REQUIRE_NOTHROW(runUserCameraDepthTest(pipeline, device, pair, kDepthStereoFps, false, false));
}

TEST_CASE("Depth: user camera and StereoDepth preserve the requested resolution") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    skipUnlessUserStereoDepthScenario(device);
    const auto pair = requireFirstStereoPairForTest(device);

    REQUIRE_NOTHROW(runUserCameraDepthTest(pipeline, device, pair, std::nullopt, true, true));
}

TEST_CASE("Depth STEREO rectified access wires and streams the backend pair", "[Depth][RectifiedOutputs]") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 5.f, std::make_pair(640U, 400U));
    // The capability query is the first access and must resolve/wire the backend.
    REQUIRE(depth->hasRectifiedOutputs());
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::STEREO);
    const auto backend = std::dynamic_pointer_cast<node::StereoDepth>(depth->getNodeMap().front());
    REQUIRE(backend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &backend->rectifiedLeft);
    REQUIRE(&depth->rectifiedRight() == &backend->rectifiedRight);
    auto leftQueue = depth->rectifiedLeft().createOutputQueue();
    auto rightQueue = depth->rectifiedRight().createOutputQueue();
    PipelineStopGuard guard(pipeline);
    pipeline.start();
    const auto left = requireStreamFrame(leftQueue, std::chrono::seconds(15));
    const auto right = requireStreamFrame(rightQueue, std::chrono::seconds(15));
    REQUIRE(left->getWidth() == 640);
    REQUIRE(right->getHeight() == 400);
}

TEST_CASE("Depth FPS profiles wire and stream the selected backend", "[Depth][FpsProfileLive]") {
    skipUnlessRvc4Device();
    struct Case {
        uint32_t width;
        uint32_t height;
        float fps;
        node::Depth::Algorithm algorithm;
    };
    const auto c = GENERATE(Case{640, 400, 30.f, node::Depth::Algorithm::AUTO},
                            Case{1280, 800, 30.f, node::Depth::Algorithm::AUTO},
                            Case{640, 400, 60.f, node::Depth::Algorithm::AUTO},
                            Case{1280, 800, 60.f, node::Depth::Algorithm::AUTO},
                            Case{640, 400, 30.f, node::Depth::Algorithm::NEURAL});
    {
        Pipeline pipeline;
        const auto device = requireDefaultDevice(pipeline);
        if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4");
        if(c.algorithm == node::Depth::Algorithm::NEURAL && !device->isNeuralDepthSupported()) SKIP("Requires NeuralDepth support");
        (void)requireFirstStereoPairForTest(device);
        const auto algorithms =
            c.algorithm == node::Depth::Algorithm::AUTO ? node::Depth::getSupportedAlgorithms(device) : std::vector{node::Depth::Algorithm::NEURAL};
        const auto models = device->getSupportedDeviceModels();
        std::optional<std::pair<node::Depth::Algorithm, node::Depth::Config>> expected;
        try {
            expected = node::DepthTestAccess::selectBackend(
                std::make_pair(c.width, c.height), c.fps, algorithms, models, true, c.algorithm == node::Depth::Algorithm::NEURAL);
        } catch(const std::runtime_error&) {
            // A pinned FPS must fail rather than silently accept a slower backend.
        }
        const auto depth = pipeline.create<node::Depth>()->build(c.algorithm, c.fps, std::make_pair(c.width, c.height));
        if(!expected) {
            REQUIRE_THROWS(depth->depth());
            return;
        }
        const auto meter = pipeline.create<node::BenchmarkIn>();
        meter->setRunOnHost(false);
        meter->sendReportEveryNMessages(30);
        depth->depth().link(meter->input);
        REQUIRE(depth->getResolvedAlgorithm() == expected->first);
        REQUIRE(depth->getResolvedConfig() == expected->second);
        const auto queue = meter->report.createOutputQueue(32, false);
        PipelineStopGuard guard(pipeline);
        pipeline.start();
        double seconds = 0;
        int64_t frames = 0;
        int warmupReports = 0;
        // Functional streaming check only; throughput is not asserted here because host/USB jitter would make CI flaky.
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while(seconds < 3.0 && std::chrono::steady_clock::now() < deadline) {
            bool timedOut = false;
            const auto report = queue->get<BenchmarkReport>(std::chrono::milliseconds(500), timedOut);
            if(timedOut || !report) continue;
            if(++warmupReports <= 2) continue;
            seconds += report->timeTotal;
            frames += report->numMessagesReceived;
        }
        REQUIRE(seconds >= 3.0);
        const auto fps = static_cast<double>(frames) / seconds;
        INFO("size=" << c.width << "x" << c.height << " target=" << c.fps << " fps=" << fps);
        REQUIRE(fps > 0.0);
        REQUIRE(fps <= static_cast<double>(c.fps) * 1.1);
    }
}

TEST_CASE("Depth: AUTO skips NAS when a camera runs faster than the explicit FPS", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !device->isNeuralDepthSupported()) {
        SKIP("Requires NeuralDepth on RVC4.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    if(defaultStereoModeForTest(device, pair) != std::make_pair(1280u, 800u)) SKIP("Requires 1280x800 stereo cameras.");
    for(const auto socket : {pair.left, pair.right}) {
        pipeline.create<node::Camera>()->build(socket, std::nullopt, 60.f);
    }
    auto depth = pipeline.create<node::Depth>();
    SECTION("NEURAL serves the FPS at another size") {
        depth->build(50.f);  // NAS is the first match at 1280x800, but needs cameras at 50 FPS or less
        REQUIRE_NOTHROW((void)depth->depth());
        REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::NEURAL);
        REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
    }
    SECTION("the error names the camera FPS when nothing serves the size") {
        depth->build(node::Depth::Algorithm::AUTO, 40.f, std::make_pair(1280u, 800u));
        REQUIRE_THROWS_WITH(depth->depth(),
                            Catch::Matchers::ContainsSubstring("requested 40 FPS") && Catch::Matchers::ContainsSubstring("camera is configured at 60 FPS"));
    }
}

TEST_CASE("Depth: explicit stereo FPS above the stereo profile only warns", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Requires RVC4 backend profiles.");
    }
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 60.f, std::make_pair(640u, 400u));
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::STEREO);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
}

TEST_CASE("Depth: pinned FPS processing geometry follows a fixed mode on only one stereo camera", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceSupportsGpuStereo(device)) SKIP("Requires GPUStereo on RVC4.");
    const auto pair = requireFirstStereoPairForTest(device);
    constexpr ProcessingSize FIXED_MODE{640, 400};
    constexpr float FPS = 40.f;  // GPUStereo serves it at 640x400 but not at 1280x800
    const bool leftFixed = GENERATE(true, false);
    CAPTURE(leftFixed);
    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, FPS);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, FPS);
    // Set the mode directly: Camera::build() rejects it on sensors without a 640x400 mode, and the size is chosen on the host.
    const auto& fixed = leftFixed ? left : right;
    fixed->properties.resolutionWidth = FIXED_MODE.first;
    fixed->properties.resolutionHeight = FIXED_MODE.second;
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::GPU_STEREO, FPS);
    REQUIRE_NOTHROW((void)depth->depth());
    for(const auto& camera : {left, right}) {
        const auto& size = camera->properties.outputRequests.back().size.value;
        REQUIRE(size.has_value());
        REQUIRE(std::get<ProcessingSize>(*size) == FIXED_MODE);
    }
    const auto features = device->getConnectedCameraFeatures();
    const bool sensorHasMode = std::any_of(features.begin(), features.end(), [&](const CameraFeatures& feature) {
        return feature.socket == fixed->getBoardSocket() && std::any_of(feature.configs.begin(), feature.configs.end(), [&](const CameraSensorConfig& config) {
                   return config.width == fixed->properties.resolutionWidth && config.height == fixed->properties.resolutionHeight && config.maxFps >= FPS;
               });
    });
    if(sensorHasMode) REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
}

TEST_CASE("Depth: an explicit stereo preset is kept at 30 FPS", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    (void)requireFirstStereoPairForTest(device);
    const auto preset = GENERATE(node::StereoDepth::PresetMode::DEFAULT, node::StereoDepth::PresetMode::FACE);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, preset, 30.f, std::make_pair(640u, 400u));
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(std::get<node::StereoDepth::PresetMode>(depth->getResolvedConfig()) == preset);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
}
