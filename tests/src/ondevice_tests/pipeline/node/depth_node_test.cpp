#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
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
#include "depthai/pipeline/node/SystemLogger.hpp"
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

    static std::pair<uint32_t, uint32_t> getWiredStereoResolution(Depth& depth, Pipeline& pipeline, const StereoPair& pair) {
        return depth.ensureStereoOutputs(pipeline, pair, std::make_pair(640u, 400u), 30.f).resolution;
    }

    static bool exceedsStereoDepthMaxResolution(uint32_t width, uint32_t height) {
        return Depth::exceedsStereoDepthMaxResolution(width, height);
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

/** A connected camera socket that is not part of the given stereo pair, if any. */
std::optional<CameraBoardSocket> socketOutsideStereoPair(const std::shared_ptr<Device>& device, const StereoPair& pair) {
    if(device == nullptr) {
        return std::nullopt;
    }
    for(const auto& cf : device->getConnectedCameraFeatures()) {
        if(cf.socket == CameraBoardSocket::AUTO) {
            continue;
        }
        if(cf.socket != pair.left && cf.socket != pair.right) {
            return cf.socket;
        }
    }
    return std::nullopt;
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

void skipIfRvc4Device() {
    if(availableDevicePlatform() == X_LINK_RVC4) {
        SKIP("Skipping Depth test: RVC4 device.");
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

/** Host queues must exist before pipeline.start() (start() calls build()). */
void requireDepthPipelineBuilds(Pipeline& pipeline, const std::shared_ptr<node::Depth>& depth) {
    REQUIRE_NOTHROW((void)&depth->depth());
    REQUIRE_NOTHROW((void)&depth->confidence());
    REQUIRE_NOTHROW(pipeline.build());
}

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

TEST_CASE("ToFStereoFusion: FPS configures stereo and ToF subnodes", "[fusion-control]") {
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
    REQUIRE(beta::node::ToFStereoFusion::getMaxFps(DeviceModelZoo::TOF_NEURAL_FUSION_1280X800) == 20.f);
    REQUIRE(beta::node::ToFStereoFusion::getMaxFps(DeviceModelZoo::TOF_NEURAL_FUSION_1024X640) == 30.f);
    REQUIRE_THROWS_WITH(fusion->build(left, right, 21.f, DeviceModelZoo::TOF_NEURAL_FUSION_1280X800),
                        "ToFStereoFusion FPS must not be above 20 for the 1280x800 network");
    REQUIRE_THROWS_WITH(fusion->build(left, right, 31.f, DeviceModelZoo::TOF_NEURAL_FUSION_1024X640),
                        "ToFStereoFusion FPS must not be above 30 for the 1024x640 network");
    left->properties.fps = CameraProperties::AUTO;
    right->properties.fps = CameraProperties::AUTO;
    fusion->build(left, right, 15.f);
    REQUIRE(fusion->tof->tofBaseNode.initialConfig->confidenceThreshold == std::optional<uint8_t>{100});
    auto depthQueue = fusion->depth.createOutputQueue(4, false);
    auto confidenceQueue = fusion->confidence.createOutputQueue(4, false);
    auto rectifiedQueue = fusion->rectification->output1.createOutputQueue(4, false);
    auto tofQueue = fusion->tof->depth.createOutputQueue(4, false);
    PipelineStopGuard guard(pipeline);
    pipeline.start();
    REQUIRE_FALSE(requireStreamFrame(depthQueue, kDepthFrameTimeout)->getData().empty());
    REQUIRE_FALSE(requireStreamFrame(confidenceQueue, kDepthFrameTimeout)->getData().empty());
    requireReceiveFpsInRange(rectifiedQueue, 12.f, 18.f);
    requireReceiveFpsInRange(tofQueue, 12.f, 18.f);
    requireReceiveFpsInRange(depthQueue, 12.f, 18.f);
}

TEST_CASE("ToFStereoFusion: depth and confidence are in the rectified left view", "[fusion]") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left);
    auto right = pipeline.create<node::Camera>()->build(pair.right);
    auto fusion = pipeline.create<beta::node::ToFStereoFusion>()->build(left, right, 15.f);
    fusion->initialConfig->setConfidenceThreshold(0.0f);
    auto depthQueue = fusion->depth.createOutputQueue(4, false);
    auto confidenceQueue = fusion->confidence.createOutputQueue(4, false);
    auto rectifiedQueue = fusion->rectification->output1.createOutputQueue(4, false);
    PipelineStopGuard guard(pipeline);
    pipeline.start();

    const auto depth = requireStreamFrame(depthQueue, kDepthFrameTimeout);
    const auto confidence = requireStreamFrame(confidenceQueue, kDepthFrameTimeout);
    const auto rectified = requireStreamFrame(rectifiedQueue, kDepthFrameTimeout);
    REQUIRE(depth->getType() == ImgFrame::Type::RAW16);
    REQUIRE(confidence->getType() == ImgFrame::Type::RAW8);
    REQUIRE(confidence->transformation.isEqualTransformation(depth->transformation));
    REQUIRE(depth->getWidth() == 1280);
    REQUIRE(depth->getHeight() == 800);
    REQUIRE(depth->transformation.isEqualTransformation(rectified->transformation));
    const auto* pixels = reinterpret_cast<const uint16_t*>(depth->getData().data());
    const size_t pixelCount = static_cast<size_t>(depth->getWidth()) * depth->getHeight();
    const auto valid = pixelCount - static_cast<size_t>(std::count(pixels, pixels + pixelCount, uint16_t{0}));
    REQUIRE(valid > pixelCount / 2);  // Without a threshold the network gives depth almost everywhere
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

TEST_CASE("Depth: available methods can be queried before creating a pipeline", "[available-methods]") {
    const auto device = std::make_shared<Device>();
    const bool hasStereoPair = !device->getStereoPairs().empty();
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    const bool hasTof = deviceReportsTofSensor(device);
    const auto models = isRvc4 && hasStereoPair ? device->getSupportedDeviceModels() : std::vector<DeviceModelZoo>{};
    std::vector<node::Depth::Algorithm> expected;
    if(hasStereoPair) {
        expected.push_back(node::Depth::Algorithm::STEREO);
    }
    if(hasStereoPair && isRvc4 && device->isNeuralDepthSupported()) {
        const std::vector<DeviceModelZoo> neuralModels = {
            DeviceModelZoo::NEURAL_DEPTH_1248X780,
            DeviceModelZoo::NEURAL_DEPTH_768X480,
            DeviceModelZoo::NEURAL_DEPTH_576X360,
            DeviceModelZoo::NEURAL_DEPTH_480X300,
            DeviceModelZoo::NEURAL_DEPTH_384X240,
            DeviceModelZoo::NEURAL_DEPTH_1056X660,
            DeviceModelZoo::NEURAL_DEPTH_960X600,
            DeviceModelZoo::NEURAL_DEPTH_864X540,
            DeviceModelZoo::NEURAL_DEPTH_288X180,
            DeviceModelZoo::NEURAL_DEPTH_192X120,
        };
        if(std::find_first_of(models.begin(), models.end(), neuralModels.begin(), neuralModels.end()) != models.end()) {
            expected.push_back(node::Depth::Algorithm::NEURAL);
        }
        if(std::find(models.begin(), models.end(), DeviceModelZoo::NEURAL_DEPTH_NANO) != models.end()) {
            expected.push_back(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO);
        }
    }
    if(deviceSupportsGpuStereo(device)) {
        expected.push_back(node::Depth::Algorithm::GPU_STEREO);
    }
    if(hasTof) {
        expected.push_back(node::Depth::Algorithm::TOF);
    }
    if(isRvc4 && hasStereoPair && hasTof && std::find(models.begin(), models.end(), DeviceModelZoo::TOF_NEURAL_FUSION_1280X800) != models.end()) {
        expected.push_back(node::Depth::Algorithm::TOF_STEREO_FUSION);
    }

    REQUIRE(node::Depth::getSupportedAlgorithms(device) == expected);
}

TEST_CASE("Depth: depth/confidence outputs exist before pipeline.build") {
    Pipeline pipeline;
    (void)requireDefaultDevice(pipeline);
    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW((void)&depth->depth());
    REQUIRE_NOTHROW((void)&depth->confidence());
}

TEST_CASE("Depth: default algorithm query matches AUTO before creating a pipeline", "[default-algorithm]") {
    const auto device = std::make_shared<Device>();
    const auto supported = node::Depth::getSupportedAlgorithms(device);
    if(device->getStereoPairs().empty() && !deviceReportsTofSensor(device)) {
        REQUIRE_THROWS(node::Depth::getDefaultAlgorithm(device));
        return;
    }

    const auto algorithm = node::Depth::getDefaultAlgorithm(device);
    REQUIRE(algorithm != node::Depth::Algorithm::AUTO);
    REQUIRE(std::find(supported.begin(), supported.end(), algorithm) != supported.end());

    Pipeline pipeline(device);
    auto depth = pipeline.create<node::Depth>();
    (void)depth->depth();
    REQUIRE(depth->getResolvedAlgorithm() == algorithm);
}

TEST_CASE("Depth: RVC4 ToF-only default query matches AUTO wiring", "[default-algorithm][tof-only]") {
    skipUnlessRvc4Device();
    const auto device = std::make_shared<Device>();
    if(device->getPlatform() != Platform::RVC4 || !device->getStereoPairs().empty() || !deviceReportsTofSensor(device)) {
        SKIP("Requires an RVC4 device with ToF and no stereo pair.");
    }
    REQUIRE(node::Depth::getSupportedAlgorithms(device) == std::vector{node::Depth::Algorithm::TOF});
    const auto algorithm = node::Depth::getDefaultAlgorithm(device);
    REQUIRE(algorithm == node::Depth::Algorithm::TOF);

    Pipeline pipeline(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::AUTO);
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE_NOTHROW((void)depth->confidence());
    REQUIRE(depth->getResolvedAlgorithm() == algorithm);
    requireDepthSingleBackendChild(*depth, "ToF");
}

TEST_CASE("Depth: build(algorithm) exposes algorithm via getRequestedAlgorithm") {
    Pipeline pipeline;
    (void)requireDefaultDevice(pipeline);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF);
    REQUIRE(depth->getRequestedAlgorithm() == node::Depth::Algorithm::TOF);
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

TEST_CASE("Depth: ToF ignores a requested stereo pair", "[stereo-pair]") {
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(!deviceReportsTofSensor(device)) {
        SKIP("Requires a connected ToF sensor.");
    }
    // Request a pair the device does not report, so the test fails if the ToF path validates the request.
    const auto pairs = device->getStereoPairs();
    const auto unreported =
        pairs.empty() ? StereoPair{CameraBoardSocket::CAM_G, CameraBoardSocket::CAM_H} : StereoPair{pairs.front().right, pairs.front().left};
    const auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF);
    depth->setStereoPair(unreported);
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(depth->getRequestedStereoPair().has_value());
    REQUIRE_FALSE(depth->getResolvedStereoPair().has_value());
}

TEST_CASE("Depth: unreported stereo pair fails at wiring", "[stereo-pair]") {
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    const auto pairs = device->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Requires a device with a stereo pair.");
    }
    const auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, node::StereoDepth::PresetMode::DEFAULT, 15.f);
    depth->setStereoPair(StereoPair{pairs.front().right, pairs.front().left});
    REQUIRE_THROWS_WITH((void)depth->depth(), Catch::Matchers::ContainsSubstring("not reported by Device::getStereoPairs()"));
    REQUIRE_FALSE(depth->getResolvedStereoPair().has_value());
}

TEST_CASE("Depth: rectified outputs come from the selected stereo pair", "[stereo-pair]") {
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    const auto pairs = device->getStereoPairs();
    if(pairs.empty()) {
        SKIP("Requires a device with a stereo pair.");
    }
    const auto pair = pairs.back();
    const auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, node::StereoDepth::PresetMode::DEFAULT, 15.f);
    depth->setStereoPair(pair);
    REQUIRE(depth->hasRectifiedOutputs());
    REQUIRE(depth->getResolvedStereoPair()->left == pair.left);
    REQUIRE(depth->getResolvedStereoPair()->right == pair.right);
    std::set<CameraBoardSocket> cameraSockets;
    for(const auto& n : pipeline.getAllNodes()) {
        if(const auto camera = std::dynamic_pointer_cast<node::Camera>(n)) {
            cameraSockets.insert(camera->getBoardSocket());
        }
    }
    REQUIRE(cameraSockets == std::set<CameraBoardSocket>{pair.left, pair.right});
    REQUIRE_NOTHROW((void)depth->rectifiedLeft());
    REQUIRE_NOTHROW((void)depth->rectifiedRight());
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

TEST_CASE("Depth: AUTO does not select ToFStereoFusion on RVC4 devices with stereo and ToF") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Skipping fusion test: requires RVC4 with a stereo pair and ToF sensor.");
    }

    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW((void)&depth->depth());
    REQUIRE(depth->getResolvedAlgorithm() != node::Depth::Algorithm::TOF_STEREO_FUSION);
    requireDepthAutoBackend(*depth, device->getPlatform(), true);
}

TEST_CASE("Depth: fusion rejects unsupported devices with an informative error", "[fusion]") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() == Platform::RVC4 && deviceReportsTofSensor(device) && !device->getStereoPairs().empty()) {
        SKIP("Requires a device without fusion support.");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF_STEREO_FUSION);
    SECTION("implicit config, depth output") {
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("TOF_STEREO_FUSION is not supported on this device"));
    }
    SECTION("explicit empty config, confidence output") {
        depth->setConfig(std::monostate{});
        REQUIRE_THROWS_WITH(depth->confidence(), Catch::Matchers::ContainsSubstring("TOF_STEREO_FUSION is not supported on this device"));
    }
    SECTION("lazy pipeline build still validates on first output access") {
        REQUIRE_NOTHROW(pipeline.build());
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("TOF_STEREO_FUSION is not supported on this device"));
    }
}

TEST_CASE("Depth: fusion rejects incompatible config", "[fusion]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF_STEREO_FUSION);
    depth->setConfig(node::StereoDepth::PresetMode::DEFAULT);
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("Depth config for TOF_STEREO_FUSION must be empty"));
}

TEST_CASE("Depth: fusion validates existing camera FPS before adding a backend", "[fusion]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF_STEREO_FUSION, 30.f);
    std::string expectedCamera;
    SECTION("left camera is slower") {
        pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 15.f);
        expectedCamera = "left";
    }
    SECTION("right camera is slower") {
        pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 15.f);
        expectedCamera = "right";
    }
    const auto nodeCount = pipeline.getAllNodes().size();
    REQUIRE_THROWS_WITH(depth->depth(), "Depth: camera " + expectedCamera + " FPS (15) must not be below requested depth FPS (30).");
    REQUIRE(depth->getNodeMap().empty());
    REQUIRE(pipeline.getAllNodes().size() == nodeCount);
    // A rejected request must leave the node reusable with a compatible explicit rate.
    depth->build(node::Depth::Algorithm::TOF_STEREO_FUSION, 15.f);
    REQUIRE_NOTHROW((void)depth->depth());
    requireDepthSingleBackendChild(*depth, "ToFStereoFusion");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<dai::beta::node::ToFStereoFusion>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
}

TEST_CASE("Depth: fusion rejects excessive FPS without changing the graph and can retry", "[fusion]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF_STEREO_FUSION, 30.f);
    const auto nodeCount = pipeline.getAllNodes().size();
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("20"));
    REQUIRE(depth->getNodeMap().empty());
    REQUIRE(pipeline.getAllNodes().size() == nodeCount);

    depth->build(node::Depth::Algorithm::TOF_STEREO_FUSION, 20.f);
    auto queue = depth->depth().createOutputQueue(4, false);
    requireDepthSingleBackendChild(*depth, "ToFStereoFusion");
    PipelineStopGuard guard(pipeline);
    pipeline.start();
    auto previous = requireStreamFrame(queue, kDepthFrameTimeout);
    for(int i = 0; i < 20; ++i) {
        auto frame = requireStreamFrame(queue, kStreamFrameTimeout);
        REQUIRE(frame->getWidth() == 1280);
        REQUIRE(frame->getHeight() == 800);
        REQUIRE_FALSE(frame->getData().empty());
        REQUIRE(frame->getTimestamp() > previous->getTimestamp());
        previous = frame;
    }
}

TEST_CASE("Depth: fusion streams depth and confidence continuously", "[fusion]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceReportsTofSensor(device) || device->getStereoPairs().empty()) {
        SKIP("Requires RVC4 with stereo and ToF.");
    }
    auto depth = pipeline.create<node::Depth>();
    float expectedFps = 20.f;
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
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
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

TEST_CASE("Depth: TOF confidence output maps to ToF confidence output") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(!deviceReportsTofSensor(device)) {
        SKIP("Skipping Depth test: device reports no ToF sensor.");
    }

    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF);
    REQUIRE_NOTHROW((void)&depth->confidence());
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::TOF);

    const auto& children = depth->getNodeMap();
    REQUIRE(children.size() == 1);
    const auto tof = std::dynamic_pointer_cast<node::ToF>(children[0]);
    REQUIRE(tof != nullptr);
    REQUIRE(&depth->confidence() == &tof->confidence);
    REQUIRE(&depth->confidence() != &tof->amplitude);
    REQUIRE_FALSE(depth->hasRectifiedOutputs());
    REQUIRE_THROWS_WITH(depth->rectifiedLeft(), Catch::Matchers::ContainsSubstring("unavailable for the TOF backend"));
    REQUIRE_THROWS_WITH(depth->rectifiedRight(), Catch::Matchers::ContainsSubstring("unavailable for the TOF backend"));
    REQUIRE(&depth->confidence() == &tof->confidence);
}

TEST_CASE("Depth: GPU_STEREO requires RVC4") {
    skipIfRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() == Platform::RVC4) {
        SKIP("Skipping negative GPU_STEREO test on RVC4.");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::GPU_STEREO);
    REQUIRE_THROWS((void)&depth->depth());
}

TEST_CASE("Depth: TOF requires connected ToF camera") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(deviceReportsTofSensor(device)) {
        SKIP("Skipping negative TOF test: device reports a ToF sensor.");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::TOF);
    REQUIRE_THROWS((void)&depth->depth());
}

TEST_CASE("Depth: resolved algorithm + config can rebuild the same backend explicitly") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    const auto platform = device->getPlatform();
    const auto hasTofSensor = deviceReportsTofSensor(device);
    if(platform != Platform::RVC2 || !hasTofSensor) {
        (void)requireFirstStereoPairForTest(device);
    }

    // Resolve once with AUTO, then feed the resolved pair into a second node's explicit build().
    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW((void)&depth->depth());
    const auto resolvedAlgorithm = depth->getResolvedAlgorithm();
    const auto resolvedConfig = depth->getResolvedConfig();

    auto explicitDepth = pipeline.create<node::Depth>();
    explicitDepth->build(resolvedAlgorithm, resolvedConfig);
    REQUIRE_NOTHROW((void)&explicitDepth->depth());
    REQUIRE(explicitDepth->getRequestedAlgorithm() == resolvedAlgorithm);
    REQUIRE(explicitDepth->getResolvedAlgorithm() == resolvedAlgorithm);
    REQUIRE(explicitDepth->getResolvedConfig() == resolvedConfig);
}

TEST_CASE("Depth: explicit algorithm + config rejects algorithms unsupported by the device") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(deviceSupportsGpuStereo(device)) {
        SKIP("Skipping negative GPU_STEREO config test: device supports GPU_STEREO.");
    }

    auto depth = pipeline.create<node::Depth>();
    depth->build(node::Depth::Algorithm::GPU_STEREO, node::Depth::Config{std::monostate{}});
    REQUIRE_THROWS_WITH((void)&depth->depth(), Catch::Matchers::ContainsSubstring("GPU_STEREO"));
}

TEST_CASE("Depth: build reuses stereo cameras created before Depth node") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    const auto platform = device->getPlatform();
    const auto hasTofSensor = deviceReportsTofSensor(device);
    const auto pair = requireFirstStereoPairForTest(device);

    auto leftCam = pipeline.create<node::Camera>()->build(pair.left);
    auto rightCam = pipeline.create<node::Camera>()->build(pair.right);

    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));

    REQUIRE_FALSE(cameraInDepthSubtree(*depth, leftCam));
    REQUIRE_FALSE(cameraInDepthSubtree(*depth, rightCam));
    REQUIRE(countStereoCamerasInDepthSubtree(*depth, pair) == 0);

    requireDepthAutoBackend(*depth, platform, hasTofSensor);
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

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO rejected off RVC4") {
    skipIfRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() == Platform::RVC4) {
        SKIP("Skipping Depth test: RVC4 device (negative NAS test not applicable).");
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE_THROWS((void)&depth->depth());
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

TEST_CASE("Depth: NEURAL_ASSISTED_STEREO rejects invalid configs") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireNasDevice(pipeline);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL_ASSISTED_STEREO);

    SECTION("StereoDepth preset") {
        depth->setConfig(node::StereoDepth::PresetMode::DEFAULT);
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("Depth config for NAS must be a DeviceModelZoo"));
    }
    SECTION("non-NeuralDepth model") {
        const auto supportedModels = device->getSupportedDeviceModels();
        const auto it = std::find_if(supportedModels.begin(), supportedModels.end(), [](DeviceModelZoo m) { return !isNasNeuralDepthModel(m); });
        if(it == supportedModels.end()) {
            SKIP("Skipping Depth test: device reports only NeuralDepth models.");
        }
        depth->setConfig(*it);
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("not a NeuralDepth model"));
    }
    SECTION("model not available on device") {
        const auto supportedModels = device->getSupportedDeviceModels();
        const auto* missing = std::find_if(std::begin(NAS_NEURAL_DEPTH_MODELS), std::end(NAS_NEURAL_DEPTH_MODELS), [&](DeviceModelZoo m) {
            return std::find(supportedModels.begin(), supportedModels.end(), m) == supportedModels.end();
        });
        if(missing == std::end(NAS_NEURAL_DEPTH_MODELS)) {
            SKIP("Skipping Depth test: device supports every NeuralDepth model.");
        }
        depth->setConfig(*missing);
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("not available on this device"));
    }
    SECTION("explicit FPS above the model limit") {
        const auto supportedModels = device->getSupportedDeviceModels();
        if(std::find(supportedModels.begin(), supportedModels.end(), DeviceModelZoo::NEURAL_DEPTH_1248X780) == supportedModels.end()) {
            SKIP("Skipping Depth test: device does not support NEURAL_DEPTH_1248X780.");
        }
        auto slow = pipeline.create<node::Depth>()->build(
            node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, node::Depth::Config{DeviceModelZoo::NEURAL_DEPTH_1248X780}, 30.f, std::nullopt);
        REQUIRE_THROWS_WITH(slow->depth(), Catch::Matchers::ContainsSubstring("runs at most"));
    }
    SECTION("existing cameras or outputs faster than the model limit or the explicit FPS") {
        const auto supportedModels = device->getSupportedDeviceModels();
        if(std::find(supportedModels.begin(), supportedModels.end(), DeviceModelZoo::NEURAL_DEPTH_1248X780) == supportedModels.end()) {
            SKIP("Skipping Depth test: device does not support NEURAL_DEPTH_1248X780.");
        }
        const bool pinOutput = GENERATE(false, true);
        CAPTURE(pinOutput);
        const auto pair = requireFirstStereoPairForTest(device);
        for(const auto socket : {pair.left, pair.right}) {
            auto camera = pipeline.create<node::Camera>()->build(socket, std::nullopt, pinOutput ? std::nullopt : std::make_optional(25.f));
            if(pinOutput) {
                camera->requestOutput({640, 400}, std::nullopt, ImgResizeMode::CROP, 25.f);
            }
        }
        const auto explicitFps = GENERATE(std::optional<float>{}, std::optional<float>{8.f});
        auto slow = pipeline.create<node::Depth>()->build(
            node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, node::Depth::Config{DeviceModelZoo::NEURAL_DEPTH_1248X780}, explicitFps);
        REQUIRE_THROWS_WITH(
            slow->depth(),
            Catch::Matchers::ContainsSubstring(explicitFps ? "at most 8 (" : "at most 8.5 (") && Catch::Matchers::ContainsSubstring("runs at 25 FPS"));
    }
    SECTION("raised camera size above the NAS maximum") {
        const auto requested = GENERATE(std::make_pair(1200u, 800u), std::make_pair(std::numeric_limits<uint32_t>::max(), 800u));
        auto large = pipeline.create<node::Depth>()->build(
            node::Depth::Algorithm::NEURAL_ASSISTED_STEREO, node::Depth::Config{DeviceModelZoo::NEURAL_DEPTH_NANO}, kDepthStereoFps, requested);
        REQUIRE_THROWS_WITH(large->depth(),
                            Catch::Matchers::ContainsSubstring("NAS does not support processing size")
                                && Catch::Matchers::ContainsSubstring("maximum supported size is 1280x800"));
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

TEST_CASE("Depth: stereo cameras created after Depth still reuse pipeline cameras") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    const auto platform = device->getPlatform();
    const auto hasTofSensor = deviceReportsTofSensor(device);
    const auto pair = requireFirstStereoPairForTest(device);

    auto depth = pipeline.create<node::Depth>();
    auto leftCam = pipeline.create<node::Camera>()->build(pair.left);
    auto rightCam = pipeline.create<node::Camera>()->build(pair.right);

    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));

    REQUIRE_FALSE(cameraInDepthSubtree(*depth, leftCam));
    REQUIRE_FALSE(cameraInDepthSubtree(*depth, rightCam));
    REQUIRE(countStereoCamerasInDepthSubtree(*depth, pair) == 0);

    requireDepthAutoBackend(*depth, platform, hasTofSensor);
}

TEST_CASE("Depth: pipeline with SystemLogger and optional third camera still builds") {
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    const auto pair = requireFirstStereoPairForTest(device);

    pipeline.create<node::SystemLogger>();
    if(const auto extra = socketOutsideStereoPair(device, pair)) {
        REQUIRE_NOTHROW(pipeline.create<node::Camera>()->build(*extra));
    }

    auto depth = pipeline.create<node::Depth>();
    REQUIRE_NOTHROW(requireDepthPipelineBuilds(pipeline, depth));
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

TEST_CASE("Depth: RVC4 AUTO selects neural model from size and fps") {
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

    auto depth = pipeline.create<node::Depth>();
    const auto supported = node::Depth::getSupportedAlgorithms(device);
    const auto models = device->getSupportedDeviceModels();
    const auto expected = node::DepthTestAccess::selectBackend(std::make_pair(640u, 400u), 30.f, supported, models, true);
    REQUIRE(expected.first == node::Depth::Algorithm::NEURAL);
    const bool has864 = std::find(models.begin(), models.end(), DeviceModelZoo::NEURAL_DEPTH_864X540) != models.end();
    // NeuralDepth support guarantees 768x480, but older catalogs may not contain 864x540.
    const auto expectedModel = has864 ? DeviceModelZoo::NEURAL_DEPTH_864X540 : DeviceModelZoo::NEURAL_DEPTH_768X480;
    REQUIRE(std::get<DeviceModelZoo>(expected.second) == expectedModel);

    depth->build(node::Depth::Algorithm::AUTO, 30.f, std::pair<uint32_t, uint32_t>{640, 400});
    REQUIRE_NOTHROW((void)&depth->depth());
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(depth->getResolvedConfig()) == std::get<DeviceModelZoo>(expected.second));
    requireDepthSingleBackendChild(*depth, "NeuralDepth");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralDepth>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
}

TEST_CASE("Depth: RVC4 AUTO uses requested output size from existing stereo cameras") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Skipping Depth test: not RVC4.");
    }
    if(!device->isNeuralDepthSupported()) {
        SKIP("Skipping Depth test: device does not support NeuralDepth.");
    }
    const auto pair = requireFirstStereoPairForTest(device);

    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 20.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 20.f);
    auto* leftOut = left->requestOutput({640, 400}, std::nullopt, ImgResizeMode::CROP, 20.f);
    auto* rightOut = right->requestOutput({640, 400}, std::nullopt, ImgResizeMode::CROP, 20.f);
    REQUIRE(leftOut != nullptr);
    REQUIRE(rightOut != nullptr);
    auto leftQueue = leftOut->createOutputQueue();
    auto rightQueue = rightOut->createOutputQueue();
    (void)leftQueue;
    (void)rightQueue;

    auto depth = pipeline.create<node::Depth>();
    const auto expected = node::DepthTestAccess::selectBackend(
        std::make_pair(640u, 400u), 20.f, node::Depth::getSupportedAlgorithms(device), device->getSupportedDeviceModels(), false);
    REQUIRE(expected.first == node::Depth::Algorithm::NEURAL);

    REQUIRE_NOTHROW((void)&depth->depth());
    REQUIRE(depth->getResolvedAlgorithm() == node::Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(depth->getResolvedConfig()) == std::get<DeviceModelZoo>(expected.second));
    requireDepthSingleBackendChild(*depth, "NeuralDepth");
    REQUIRE(depth->hasRectifiedOutputs());
    const auto rectifiedBackend = std::dynamic_pointer_cast<node::NeuralDepth>(depth->getNodeMap().front());
    REQUIRE(rectifiedBackend != nullptr);
    REQUIRE(&depth->rectifiedLeft() == &rectifiedBackend->rectification->output1);
    REQUIRE(&depth->rectifiedRight() == &rectifiedBackend->rectification->output2);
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

TEST_CASE("Depth: explicit FPS above every profile throws a clear error", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !device->isNeuralDepthSupported()) {
        SKIP("Requires RVC4 backend profiles.");
    }
    (void)requireFirstStereoPairForTest(device);
    const auto algorithm = GENERATE(node::Depth::Algorithm::AUTO, node::Depth::Algorithm::NEURAL);
    auto depth = pipeline.create<node::Depth>()->build(algorithm, 1000.f);
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("1000"));
    REQUIRE(depth->getNodeMap().empty());
}

TEST_CASE("Depth: explicit FPS must be positive and finite", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    (void)requireFirstStereoPairForTest(device);
    const float fps = GENERATE(0.f, -5.f, std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity());
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, fps, std::make_pair(640u, 400u));
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("positive and finite"));
    REQUIRE(depth->getNodeMap().empty());
}

TEST_CASE("Depth: explicit NEURAL model that cannot reach the requested FPS throws", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !device->isNeuralDepthSupported()) {
        SKIP("Requires NeuralDepth on RVC4.");
    }
    const auto models = device->getSupportedDeviceModels();
    const auto model = DeviceModelZoo::NEURAL_DEPTH_1248X780;
    if(std::find(models.begin(), models.end(), model) == models.end()) {
        SKIP("Requires the 1248x780 NeuralDepth model.");
    }
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL, model, 30.f, std::nullopt);
    REQUIRE_THROWS_WITH(depth->depth(),
                        Catch::Matchers::ContainsSubstring("NEURAL_DEPTH_1248X780 cannot serve the requested 30 FPS at 1248x780")
                            && Catch::Matchers::ContainsSubstring("limit at that size is 20 FPS"));
}

TEST_CASE("Depth: explicit NEURAL drops a preferred size that no model serves at the FPS", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !device->isNeuralDepthSupported()) {
        SKIP("Requires NeuralDepth on RVC4.");
    }
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::NEURAL, 60.f, std::make_pair(1280u, 800u));
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(std::get<DeviceModelZoo>(depth->getResolvedConfig()) == DeviceModelZoo::NEURAL_DEPTH_768X480);
}

TEST_CASE("Depth: explicit FPS selects at the camera size and ignores larger preview streams", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !device->isNeuralDepthSupported()) {
        SKIP("Requires NeuralDepth on RVC4.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    const auto cameraMode = defaultStereoModeForTest(device, pair);
    if(!cameraMode) SKIP("Requires bounded full-FOV camera modes.");
    const auto models = device->getSupportedDeviceModels();
    const auto algorithm = GENERATE(node::Depth::Algorithm::AUTO, node::Depth::Algorithm::NEURAL);
    const bool preview = GENERATE(false, true);
    std::vector<std::shared_ptr<MessageQueue>> previewQueues;
    if(preview) {
        for(const auto socket : {pair.left, pair.right}) {
            auto camera = pipeline.create<node::Camera>()->build(socket, std::nullopt, 30.f);
            previewQueues.push_back(camera->requestOutput({1280, 800}, std::nullopt, ImgResizeMode::CROP, 30.f)->createOutputQueue());
        }
    }
    auto depth = pipeline.create<node::Depth>();
    std::optional<ProcessingSize> preferredSize;
    SECTION("automatic processing size") {
        depth->build(algorithm, 30.f);
    }
    SECTION("preferred size within the model tensor-cover band") {
        preferredSize = std::make_pair(640u, 400u);
        depth->build(algorithm, 30.f, preferredSize);
    }
    const auto candidates =
        algorithm == node::Depth::Algorithm::AUTO ? node::Depth::getSupportedAlgorithms(device) : std::vector{node::Depth::Algorithm::NEURAL};
    // Pure selection tests cover the profile boundaries; this checks live wiring against this device's model catalog.
    const auto expected = node::DepthTestAccess::selectBackend(
        preferredSize ? preferredSize : cameraMode, 30.f, candidates, models, true, !preferredSize || algorithm == node::Depth::Algorithm::NEURAL);
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(depth->getResolvedAlgorithm() == expected.first);
    REQUIRE(depth->getResolvedConfig() == expected.second);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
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

TEST_CASE("Depth: explicit stereo FPS selects a preset that can serve the exact request", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Requires RVC4 backend profiles.");
    }
    (void)requireFirstStereoPairForTest(device);
    // 17 FPS: the DEFAULT selection row allows 16 FPS, so without the safety margin FAST_ACCURACY is chosen.
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 17.f, std::make_pair(640u, 400u));
    REQUIRE_NOTHROW((void)depth->depth());
    REQUIRE(std::get<node::StereoDepth::PresetMode>(depth->getResolvedConfig()) == node::StereoDepth::PresetMode::FAST_ACCURACY);
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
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

TEST_CASE("Depth: explicit stereo reports width alignment before the size limit", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 30.f, std::make_pair(648u, 400u));
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("width to be a multiple of 16"));
}

TEST_CASE("Depth: wired processing size is independent of larger preview requests", "[Depth][ExplicitFps]") {
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 30.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 30.f);
    auto leftPreview = left->requestOutput(kUserStereoSensorResolution, std::nullopt, ImgResizeMode::CROP, 30.f)->createOutputQueue();
    auto rightPreview = right->requestOutput(kUserStereoSensorResolution, std::nullopt, ImgResizeMode::CROP, 30.f)->createOutputQueue();
    auto depth = pipeline.create<node::Depth>();
    REQUIRE(node::DepthTestAccess::getWiredStereoResolution(*depth, pipeline, pair) == std::make_pair(640u, 400u));
    REQUIRE(left->getMaxRequestedWidth() == kUserStereoSensorResolution.first);
    REQUIRE(right->getMaxRequestedWidth() == kUserStereoSensorResolution.first);
}

TEST_CASE("Depth: explicit FPS rejects a slower existing camera before adding a backend", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) {
        SKIP("Requires RVC4 FPS validation.");
    }
    const auto pair = requireFirstStereoPairForTest(device);
    const auto algorithm = GENERATE(node::Depth::Algorithm::AUTO, node::Depth::Algorithm::STEREO, node::Depth::Algorithm::NEURAL);
    if(algorithm == node::Depth::Algorithm::NEURAL) {
        if(!device->isNeuralDepthSupported()) SKIP("Requires NeuralDepth support.");
        try {
            (void)node::DepthTestAccess::selectBackend(
                std::make_pair(640u, 400u), 30.f, {node::Depth::Algorithm::NEURAL}, device->getSupportedDeviceModels(), true);
        } catch(const std::runtime_error&) {
            SKIP("Requires a NeuralDepth model that can serve 640x400 at 30 FPS.");
        }
    }
    const bool slowLeft = GENERATE(false, true);
    pipeline.create<node::Camera>()->build(pair.left, std::nullopt, slowLeft ? 15.f : 30.f);
    pipeline.create<node::Camera>()->build(pair.right, std::nullopt, slowLeft ? 30.f : 15.f);
    auto depth = pipeline.create<node::Depth>()->build(algorithm, 30.f, std::make_pair(640u, 400u));
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("must not be below requested depth FPS"));
    REQUIRE(depth->getNodeMap().empty());
}

TEST_CASE("Depth: explicit GPU config is validated before adding a backend", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4 || !deviceSupportsGpuStereo(device)) {
        SKIP("Requires GPUStereo on RVC4.");
    }
    (void)requireFirstStereoPairForTest(device);
    auto depth = pipeline.create<node::Depth>();
    SECTION("FPS above the limit at the size") {
        depth->build(node::Depth::Algorithm::GPU_STEREO, std::monostate{}, 30.f, std::make_pair(1920u, 1440u));
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::StartsWith("Depth: GPU_STEREO cannot serve the requested 30 FPS at 1920x1440"));
    }
    SECTION("size above every profile") {
        depth->build(node::Depth::Algorithm::GPU_STEREO, std::monostate{}, 5.f, std::make_pair(3000u, 2000u));
        REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("3000x2000 is not supported by GPU_STEREO"));
    }
    REQUIRE(depth->getNodeMap().empty());
}

TEST_CASE("Depth: pinned FPS processing geometry ignores smaller previews without a preferred size", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    const auto pair = requireFirstStereoPairForTest(device);
    const auto expected = defaultStereoModeForTest(device, pair);
    if(!expected) SKIP("Requires bounded full-FOV camera modes.");
    if(expected->first > 1280 || expected->second > 1280 || expected->first % 16 != 0 || *expected == ProcessingSize{640u, 400u}) {
        SKIP("Requires a StereoDepth-compatible default mode distinct from the preview size.");
    }
    const bool preview = GENERATE(false, true);
    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 30.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 30.f);
    std::vector<std::shared_ptr<MessageQueue>> previewQueues;
    if(preview) {
        previewQueues.push_back(left->requestOutput({640, 400}, std::nullopt, ImgResizeMode::CROP, 30.f)->createOutputQueue());
        previewQueues.push_back(right->requestOutput({640, 400}, std::nullopt, ImgResizeMode::CROP, 30.f)->createOutputQueue());
    }
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 30.f);
    REQUIRE_NOTHROW((void)depth->depth());
    for(const auto& camera : {left, right}) {
        REQUIRE_FALSE(camera->properties.outputRequests.empty());
        const auto& size = camera->properties.outputRequests.back().size.value;
        REQUIRE(size.has_value());
        REQUIRE(std::holds_alternative<ProcessingSize>(*size));
        REQUIRE(std::get<ProcessingSize>(*size) == *expected);
    }
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
}

TEST_CASE("Depth: pinned FPS processing geometry follows a fixed camera sensor mode", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left, kUserStereoSensorResolution, 30.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, kUserStereoSensorResolution, 30.f);
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, 30.f);
    REQUIRE_NOTHROW((void)depth->depth());
    for(const auto& camera : {left, right}) {
        const auto& size = camera->properties.outputRequests.back().size.value;
        REQUIRE(size.has_value());
        REQUIRE(std::get<ProcessingSize>(*size) == kUserStereoSensorResolution);
    }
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

TEST_CASE("Depth: invalid dimensions leave cameras and backend untouched for retry", "[Depth][ExplicitFps]") {
    skipUnlessRvc4Device();
    Pipeline pipeline;
    const auto device = requireDefaultDevice(pipeline);
    if(device->getPlatform() != Platform::RVC4) SKIP("Requires RVC4.");
    const auto pair = requireFirstStereoPairForTest(device);
    auto left = pipeline.create<node::Camera>()->build(pair.left, std::nullopt, 30.f);
    auto right = pipeline.create<node::Camera>()->build(pair.right, std::nullopt, 30.f);
    const auto size = GENERATE(std::make_pair(640u, 0u), std::make_pair(0u, 400u), std::make_pair(0u, 0u));
    auto depth = pipeline.create<node::Depth>()->build(node::Depth::Algorithm::STEREO, node::StereoDepth::PresetMode::FAST_ACCURACY, 30.f, size);
    REQUIRE_THROWS_WITH(depth->depth(), Catch::Matchers::ContainsSubstring("must be positive"));
    REQUIRE(depth->getNodeMap().empty());
    REQUIRE(left->properties.outputRequests.empty());
    REQUIRE(right->properties.outputRequests.empty());
    depth->build(node::Depth::Algorithm::STEREO, 30.f, std::make_pair(640u, 400u));
    REQUIRE_NOTHROW(startPipelineAndRequireFirstFrames(pipeline, depth));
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
