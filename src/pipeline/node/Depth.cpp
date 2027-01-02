#include "depthai/pipeline/node/Depth.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>
#include <string>
#include <utility>
#include <variant>

#include "depthai/device/Platform.hpp"
#include "depthai/device/Version.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageFiltersConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/CameraFeatures.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"

namespace dai {
namespace node {

namespace {

constexpr DeviceModelZoo DEFAULT_NEURAL_DEPTH_MODEL = DeviceModelZoo::NEURAL_DEPTH_LARGE;
constexpr DeviceModelZoo DEFAULT_NAS_NEURAL_MODEL = DeviceModelZoo::NEURAL_DEPTH_NANO;
constexpr bool DEFAULT_NAS_RECTIFY = true;
constexpr uint32_t NAS_STEREO_WIDTH_ALIGNMENT = 128;  // NAS StereoDepth EVA pyramid asserts (PYR: eStatus == EVA_SUCCESS) on other widths
constexpr uint32_t NAS_STEREO_HEIGHT_ALIGNMENT = 4;   // odd heights fail at pipeline start, other even heights stream at a third of the FPS
constexpr float DEFAULT_TARGET_FPS = 30.f;
constexpr float SELECTION_FPS_SAFETY_MARGIN = 0.9f;
constexpr float NEURAL_TENSOR_COVER_SCALE = 1.4142135f;
constexpr uint32_t STEREO_DEPTH_WIDTH_ALIGNMENT = 16;

constexpr std::array<std::pair<DeviceModelZoo, float>, 10> CONSERVATIVE_NEURAL_MODEL_MAX_FPS = {{
    {DeviceModelZoo::NEURAL_DEPTH_1248X780, 8.5f},  // below the NEURAL rows: NAS stalls above these on OS 1.41 and 1.44
    {DeviceModelZoo::NEURAL_DEPTH_1056X660, 12.5f},
    {DeviceModelZoo::NEURAL_DEPTH_960X600, 14.f},
    {DeviceModelZoo::NEURAL_DEPTH_864X540, 18.f},
    {DeviceModelZoo::NEURAL_DEPTH_768X480, 22.f},
    {DeviceModelZoo::NEURAL_DEPTH_576X360, 38.f},
    {DeviceModelZoo::NEURAL_DEPTH_480X300, 56.f},
    {DeviceModelZoo::NEURAL_DEPTH_384X240, 60.f},
    {DeviceModelZoo::NEURAL_DEPTH_288X180, 60.f},
    {DeviceModelZoo::NEURAL_DEPTH_192X120, 60.f},
}};

constexpr std::optional<float> conservativeNeuralModelMaxFps(DeviceModelZoo model) {
    for(const auto& [tableModel, maxFps] : CONSERVATIVE_NEURAL_MODEL_MAX_FPS) {
        if(tableModel == model) return maxFps;
    }
    return std::nullopt;
}

constexpr float DEFAULT_NAS_MAX_FPS = *conservativeNeuralModelMaxFps(DEFAULT_NAS_NEURAL_MODEL);

struct BackendProfile {  // Rows are in priority order. Neural FPS: https://docs.luxonis.com/overview/toplevel-features/depth/
    Depth::Algorithm algorithm;
    Depth::Config config;
    std::pair<uint32_t, uint32_t> maxSize;
    float maxFps;
};

constexpr BackendProfile neural(DeviceModelZoo model, uint32_t width, uint32_t height, float maxFps) {
    return {Depth::Algorithm::NEURAL, model, {width, height}, maxFps};
}

constexpr BackendProfile stereo(StereoDepth::PresetMode preset, float maxFps) {
    return {Depth::Algorithm::STEREO, preset, {1280, 1280}, maxFps};
}

constexpr BackendProfile noConfig(Depth::Algorithm algorithm, uint32_t width, uint32_t height, float maxFps) {
    return {algorithm, std::monostate{}, {width, height}, maxFps};
}

inline constexpr std::array BACKEND_PROFILES = {
    neural(DeviceModelZoo::NEURAL_DEPTH_1248X780, 1248, 780, 20.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_1056X660, 1056, 660, 30.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_960X600, 960, 600, 38.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_864X540, 864, 540, 45.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_768X480, 768, 480, 60.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_576X360, 576, 360, 60.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_480X300, 480, 300, 60.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_384X240, 384, 240, 60.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_288X180, 288, 180, 60.f),
    neural(DeviceModelZoo::NEURAL_DEPTH_192X120, 192, 120, 60.f),

    noConfig(Depth::Algorithm::NEURAL_ASSISTED_STEREO, 1280, 800, DEFAULT_NAS_MAX_FPS),

    stereo(StereoDepth::PresetMode::DEFAULT, 16.f),
    stereo(StereoDepth::PresetMode::FAST_ACCURACY, 30.f),
    stereo(StereoDepth::PresetMode::FAST_DENSITY, 30.f),

    noConfig(Depth::Algorithm::GPU_STEREO, 2592, 1944, 5.f),
    noConfig(Depth::Algorithm::GPU_STEREO, 1280, 800, 30.f),
    noConfig(Depth::Algorithm::GPU_STEREO, 640, 400, 55.f),
};

const Version MIN_FAST_NEURAL_OS{1, 47, 0};

bool modelPassesOptionalFilter(DeviceModelZoo model, const std::vector<DeviceModelZoo>& modelFilter) {
    return modelFilter.empty() || std::find(modelFilter.begin(), modelFilter.end(), model) != modelFilter.end();
}

bool isModelSupportedByDevice(DeviceModelZoo model, const std::vector<DeviceModelZoo>& supportedModels) {
    return std::find(supportedModels.begin(), supportedModels.end(), model) != supportedModels.end();
}

bool supportsAlgorithm(const std::vector<Depth::Algorithm>& supported, Depth::Algorithm algorithm) {
    return std::find(supported.begin(), supported.end(), algorithm) != supported.end();
}

const char* algorithmName(Depth::Algorithm algorithm) {
    switch(algorithm) {
        case Depth::Algorithm::AUTO:
            return "AUTO";
        case Depth::Algorithm::STEREO:
            return "STEREO";
        case Depth::Algorithm::NEURAL:
            return "NEURAL";
        case Depth::Algorithm::NEURAL_ASSISTED_STEREO:
            return "NEURAL_ASSISTED_STEREO";
        case Depth::Algorithm::TOF:
            return "TOF";
        case Depth::Algorithm::TOF_STEREO_FUSION:
            return "TOF_STEREO_FUSION";
        case Depth::Algorithm::GPU_STEREO:
            return "GPU_STEREO";
    }
    return "UNKNOWN";
}

const char* presetModeName(StereoDepth::PresetMode preset) {
    switch(preset) {
        case StereoDepth::PresetMode::FAST_ACCURACY:
            return "FAST_ACCURACY";
        case StereoDepth::PresetMode::FAST_DENSITY:
            return "FAST_DENSITY";
        case StereoDepth::PresetMode::DEFAULT:
            return "DEFAULT";
        case StereoDepth::PresetMode::FACE:
            return "FACE";
        case StereoDepth::PresetMode::HIGH_DETAIL:
            return "HIGH_DETAIL";
        case StereoDepth::PresetMode::ROBOTICS:
            return "ROBOTICS";
        case StereoDepth::PresetMode::DENSITY:
            return "DENSITY";
        case StereoDepth::PresetMode::ACCURACY:
            return "ACCURACY";
    }
    return "UNKNOWN";
}

const char* deviceModelZooName(DeviceModelZoo model) {
    switch(model) {
        case DeviceModelZoo::NEURAL_DEPTH_1248X780:
            return "NEURAL_DEPTH_1248X780";
        case DeviceModelZoo::NEURAL_DEPTH_768X480:
            return "NEURAL_DEPTH_768X480";
        case DeviceModelZoo::NEURAL_DEPTH_576X360:
            return "NEURAL_DEPTH_576X360";
        case DeviceModelZoo::NEURAL_DEPTH_480X300:
            return "NEURAL_DEPTH_480X300";
        case DeviceModelZoo::NEURAL_DEPTH_384X240:
            return "NEURAL_DEPTH_384X240";
        case DeviceModelZoo::NEURAL_DEPTH_1056X660:
            return "NEURAL_DEPTH_1056X660";
        case DeviceModelZoo::NEURAL_DEPTH_960X600:
            return "NEURAL_DEPTH_960X600";
        case DeviceModelZoo::NEURAL_DEPTH_864X540:
            return "NEURAL_DEPTH_864X540";
        case DeviceModelZoo::NEURAL_DEPTH_288X180:
            return "NEURAL_DEPTH_288X180";
        case DeviceModelZoo::NEURAL_DEPTH_192X120:
            return "NEURAL_DEPTH_192X120";
        case DeviceModelZoo::TOF_NEURAL_FUSION_672X804:
            return "TOF_NEURAL_FUSION_672X804";
    }
    return "UNKNOWN";
}

const char* configName(const Depth::Config& config) {
    if(std::holds_alternative<std::monostate>(config)) {
        return "none";
    }
    if(const auto* model = std::get_if<DeviceModelZoo>(&config)) {
        return deviceModelZooName(*model);
    }
    if(const auto* preset = std::get_if<StereoDepth::PresetMode>(&config)) {
        return presetModeName(*preset);
    }
    return "UNKNOWN";
}

void validateExplicitConfig(Depth::Algorithm algorithm,
                            const Depth::Config& config,
                            const std::vector<Depth::Algorithm>& supportedAlgorithms,
                            const std::vector<DeviceModelZoo>& supportedModels) {
    DAI_CHECK_V(algorithm != Depth::Algorithm::AUTO, "Depth: a config can only be pinned together with a concrete algorithm (not AUTO).");
    DAI_CHECK_V(supportsAlgorithm(supportedAlgorithms, algorithm), "Depth selected algorithm {} is not supported on this device.", algorithmName(algorithm));

    switch(algorithm) {
        case Depth::Algorithm::NEURAL: {
            const auto* model = std::get_if<DeviceModelZoo>(&config);
            DAI_CHECK_V(model != nullptr, "Depth config for NEURAL must be a DeviceModelZoo model.");
            DAI_CHECK_V(isModelSupportedByDevice(*model, supportedModels), "Depth selected NeuralDepth model is not available on this device.");
            break;
        }
        case Depth::Algorithm::STEREO:
            DAI_CHECK_V(std::holds_alternative<StereoDepth::PresetMode>(config), "Depth config for STEREO must be a StereoDepth::PresetMode.");
            break;
        case Depth::Algorithm::NEURAL_ASSISTED_STEREO:
            if(const auto* model = std::get_if<DeviceModelZoo>(&config)) {
                DAI_CHECK_V(isModelSupportedByDevice(*model, supportedModels), "Depth selected NAS neural model is not available on this device.");
                DAI_CHECK_V(conservativeNeuralModelMaxFps(*model).has_value(), "Depth selected NAS model is not a NeuralDepth model.");
            } else {
                DAI_CHECK_V(std::holds_alternative<std::monostate>(config), "Depth config for NAS must be a DeviceModelZoo NeuralDepth model or empty.");
            }
            break;
        case Depth::Algorithm::GPU_STEREO:
        case Depth::Algorithm::TOF:
        case Depth::Algorithm::TOF_STEREO_FUSION:
            DAI_CHECK_V(std::holds_alternative<std::monostate>(config), "Depth config for {} must be empty (std::monostate).", algorithmName(algorithm));
            break;
        case Depth::Algorithm::AUTO:
            break;
    }
}

DeviceModelZoo neuralModelFromConfig(const Depth::Config& config, DeviceModelZoo defaultModel = DEFAULT_NEURAL_DEPTH_MODEL) {
    if(const auto* m = std::get_if<DeviceModelZoo>(&config)) {
        return *m;
    }
    return defaultModel;
}

StereoDepth::PresetMode stereoPresetFromConfig(const Depth::Config& config) {
    if(const auto* p = std::get_if<StereoDepth::PresetMode>(&config)) {
        return *p;
    }
    return StereoDepth::PresetMode::DEFAULT;
}

bool resolutionFits(const BackendProfile& profile, std::pair<uint32_t, uint32_t> resolution) {
    const auto [maxWidth, maxHeight] = profile.maxSize;
    if(profile.algorithm == Depth::Algorithm::STEREO && resolution.first % STEREO_DEPTH_WIDTH_ALIGNMENT != 0) return false;
    if(profile.algorithm == Depth::Algorithm::NEURAL) {
        const uint32_t minW = static_cast<uint32_t>(static_cast<float>(maxWidth) / NEURAL_TENSOR_COVER_SCALE);
        const uint32_t maxW = static_cast<uint32_t>(static_cast<float>(maxWidth) * NEURAL_TENSOR_COVER_SCALE);
        const uint32_t minH = static_cast<uint32_t>(static_cast<float>(maxHeight) / NEURAL_TENSOR_COVER_SCALE);
        const uint32_t maxH = static_cast<uint32_t>(static_cast<float>(maxHeight) * NEURAL_TENSOR_COVER_SCALE);
        return resolution.first >= minW && resolution.first <= maxW && resolution.second >= minH && resolution.second <= maxH;
    }
    return resolution.first <= maxWidth && resolution.second <= maxHeight;
}

bool profilePassesModelFilter(const BackendProfile& profile, const std::vector<DeviceModelZoo>& modelFilter) {
    if(const auto* model = std::get_if<DeviceModelZoo>(&profile.config)) {
        return modelPassesOptionalFilter(*model, modelFilter);
    }
    return true;
}

float profileMaxFps(const BackendProfile& profile, const std::optional<Version>& osVersion) {
    if(profile.algorithm != Depth::Algorithm::NEURAL || (osVersion && *osVersion >= MIN_FAST_NEURAL_OS)) {
        return profile.maxFps;
    }
    return conservativeNeuralModelMaxFps(std::get<DeviceModelZoo>(profile.config)).value_or(profile.maxFps);
}

template <typename Predicate>
std::optional<BackendProfile> findBackendProfile(Predicate&& predicate) {
    for(const auto& profile : BACKEND_PROFILES) {
        if(predicate(profile)) {
            return profile;
        }
    }
    return std::nullopt;
}

bool profileMatches(const BackendProfile& profile,
                    const std::vector<Depth::Algorithm>& supportedAlgorithms,
                    const std::vector<DeviceModelZoo>& modelFilter,
                    float requiredFps,
                    std::optional<std::pair<uint32_t, uint32_t>> resolution,
                    const std::optional<Version>& osVersion) {
    if(!supportsAlgorithm(supportedAlgorithms, profile.algorithm)) {
        return false;
    }
    if(profileMaxFps(profile, osVersion) < requiredFps) {
        return false;
    }
    if(!profilePassesModelFilter(profile, modelFilter)) {
        return false;
    }
    if(resolution.has_value() && !resolutionFits(profile, *resolution)) {
        return false;
    }
    return true;
}

std::optional<BackendProfile> pickHighestFpsForResolution(std::pair<uint32_t, uint32_t> resolution,
                                                          const std::vector<Depth::Algorithm>& supportedAlgorithms,
                                                          const std::vector<DeviceModelZoo>& modelFilter,
                                                          const std::optional<Version>& osVersion) {
    std::optional<BackendProfile> best;
    for(const auto& profile : BACKEND_PROFILES) {
        if(!supportsAlgorithm(supportedAlgorithms, profile.algorithm)) continue;
        if(!profilePassesModelFilter(profile, modelFilter)) continue;
        if(!resolutionFits(profile, resolution)) continue;
        if(!best || profileMaxFps(profile, osVersion) > profileMaxFps(*best, osVersion)) {
            best = profile;
        }
    }
    return best;
}

std::optional<DeviceModelZoo> pickNeuralModel(float requiredFps,
                                              std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                              const std::vector<DeviceModelZoo>& modelFilter,
                                              const std::optional<Version>& osVersion) {
    const auto picked = findBackendProfile([&](const BackendProfile& profile) {
        return profile.algorithm == Depth::Algorithm::NEURAL && profileMaxFps(profile, osVersion) >= requiredFps
               && profilePassesModelFilter(profile, modelFilter) && (!resolution.has_value() || resolutionFits(profile, *resolution));
    });
    if(picked) {
        return std::get<DeviceModelZoo>(picked->config);
    }
    return std::nullopt;
}

std::optional<StereoDepth::PresetMode> pickStereoPreset(float requiredFps, std::optional<std::pair<uint32_t, uint32_t>> resolution) {
    const auto picked = findBackendProfile([&](const BackendProfile& profile) {
        return profile.algorithm == Depth::Algorithm::STEREO && profile.maxFps >= requiredFps
               && (!resolution.has_value() || resolutionFits(profile, *resolution));
    });
    if(picked) {
        return std::get<StereoDepth::PresetMode>(picked->config);
    }
    return std::nullopt;
}

bool anyProfileFits(Depth::Algorithm algorithm, std::pair<uint32_t, uint32_t> resolution) {
    return findBackendProfile([&](const BackendProfile& profile) { return profile.algorithm == algorithm && resolutionFits(profile, resolution); }).has_value();
}

std::pair<uint32_t, uint32_t> maxResolutionForAlgorithm(Depth::Algorithm algorithm) {
    std::pair<uint32_t, uint32_t> maxResolution{0, 0};
    for(const auto& profile : BACKEND_PROFILES) {
        if(profile.algorithm != algorithm) continue;
        maxResolution.first = std::max(maxResolution.first, profile.maxSize.first);
        maxResolution.second = std::max(maxResolution.second, profile.maxSize.second);
    }
    return maxResolution;
}

float pinnedCameraFps(const std::shared_ptr<Camera>& camera) {
    if(!camera) return 0.f;
    if(camera->properties.fps != CameraProperties::AUTO) return camera->properties.fps;
    const auto& requests = camera->properties.outputRequests;
    const bool anyFps = std::any_of(requests.begin(), requests.end(), [](const ImgFrameCapability& request) { return request.fps.value.has_value(); });
    return anyFps ? camera->getMaxRequestedFps() : 0.f;
}

float targetFpsWithDefault(float targetFps) {
    return targetFps > 0.f ? targetFps : DEFAULT_TARGET_FPS;
}

std::pair<std::shared_ptr<Camera>, std::shared_ptr<Camera>> findCamerasForPair(const Pipeline& pipeline,
                                                                               const StereoPair& pair,
                                                                               const std::shared_ptr<Device>& device) {
    std::shared_ptr<Camera> left;
    std::shared_ptr<Camera> right;
    for(const auto& node : pipeline.getAllNodes()) {
        if(std::strcmp(node->getName(), Camera::NAME) != 0) {
            continue;
        }
        auto cam = std::static_pointer_cast<Camera>(node);
        if(device != nullptr && cam->getDevice() != nullptr && cam->getDevice() != device) {
            continue;
        }
        const auto socket = cam->getBoardSocket();
        if(socket == pair.left) {
            left = std::move(cam);
        } else if(socket == pair.right) {
            right = std::move(cam);
        }
    }
    return {left, right};
}

std::optional<std::pair<uint32_t, uint32_t>> sizeFromExistingCameras(const std::shared_ptr<Camera>& left, const std::shared_ptr<Camera>& right) {
    if(!left || !right) {
        return std::nullopt;
    }
    const uint32_t width = left->getMaxRequestedWidth();
    const uint32_t height = left->getMaxRequestedHeight();
    if(width > 0 && height > 0 && width == right->getMaxRequestedWidth() && height == right->getMaxRequestedHeight()) {
        return {{width, height}};
    }
    return std::nullopt;
}

std::optional<std::pair<uint32_t, uint32_t>> sizeFromDeviceFeatures(const std::shared_ptr<Device>& device,
                                                                    const StereoPair& pair,
                                                                    const std::shared_ptr<Camera>& left = nullptr,
                                                                    const std::shared_ptr<Camera>& right = nullptr) {
    const auto features = device->getConnectedCameraFeatures();
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    auto sensorSize = [&](CameraBoardSocket socket, const std::shared_ptr<Camera>& camera) -> std::optional<std::pair<uint32_t, uint32_t>> {
        if(camera && camera->properties.resolutionWidth > 0 && camera->properties.resolutionHeight > 0) {
            return std::make_pair(camera->getMaxWidth(), camera->getMaxHeight());
        }
        for(const auto& f : features) {
            if(f.socket == socket && f.width > 0 && f.height > 0) {
                if(isRvc4) return utility::findDefaultFullResolutionSize(f);
                return std::make_pair(static_cast<uint32_t>(f.width), static_cast<uint32_t>(f.height));
            }
        }
        return std::nullopt;
    };
    const auto leftSize = sensorSize(pair.left, left);
    const auto rightSize = sensorSize(pair.right, right);
    if(!leftSize && !rightSize) return std::nullopt;
    if(leftSize && !rightSize) return leftSize;
    if(rightSize && !leftSize) return rightSize;
    return std::make_pair(std::min(leftSize->first, rightSize->first), std::min(leftSize->second, rightSize->second));
}

std::pair<uint32_t, uint32_t> neuralCameraSize(std::optional<std::pair<uint32_t, uint32_t>> sensorSize, std::pair<uint32_t, uint32_t> modelSize) {
    const bool rectificationCanScale =
        sensorSize && sensorSize->first >= modelSize.first && uint64_t(sensorSize->first) * modelSize.second == uint64_t(sensorSize->second) * modelSize.first;
    return rectificationCanScale ? *sensorSize : modelSize;
}

StereoPair requireFirstStereoPair(const std::shared_ptr<Device>& device) {
    const auto pairs = device->getStereoPairs();
    DAI_CHECK_V(!pairs.empty(), "Device has no stereo camera pair for Depth node.");
    return pairs[0];
}

bool cameraFeaturesIncludeTof(const std::vector<dai::CameraFeatures>& features) {
    for(const auto& cf : features) {
        for(const auto sensorType : cf.supportedTypes) {
            if(sensorType == dai::CameraSensorType::TOF) {
                return true;
            }
        }
    }
    return false;
}

void validateStereoDepthResolution(uint32_t width, uint32_t height) {
    DAI_CHECK_V(width % STEREO_DEPTH_WIDTH_ALIGNMENT == 0,
                "Depth: StereoDepth requires width to be a multiple of {} (requested {}x{}).",
                STEREO_DEPTH_WIDTH_ALIGNMENT,
                width,
                height);
}

struct WiringInputs {
    float targetFps{};
    std::optional<std::pair<uint32_t, uint32_t>> resolution{};
};

WiringInputs gatherWiringInputs(const std::shared_ptr<Device>& device,
                                const StereoPair& pair,
                                const std::shared_ptr<Camera>& left,
                                const std::shared_ptr<Camera>& right,
                                std::optional<float> stereoOutputFps,
                                std::optional<std::pair<uint32_t, uint32_t>> sizeOverride) {
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    WiringInputs inputs{};
    inputs.targetFps = stereoOutputFps.value_or(0.f);
    if(inputs.targetFps <= 0.f && left && right) {
        inputs.targetFps = std::max(left->getMaxRequestedFps(), right->getMaxRequestedFps());
    }
    inputs.targetFps = targetFpsWithDefault(inputs.targetFps);

    inputs.resolution = sizeOverride;
    if(!inputs.resolution && stereoOutputFps && isRvc4) {  // previews must not set the processing size
        inputs.resolution = sizeFromDeviceFeatures(device, pair, left, right);
    } else if(!inputs.resolution) {
        inputs.resolution = sizeFromExistingCameras(left, right);
        if(!inputs.resolution) inputs.resolution = sizeFromDeviceFeatures(device, pair);
    }
    return inputs;
}

std::optional<StereoDepth::PresetMode> pickFastestStereoPreset(std::optional<std::pair<uint32_t, uint32_t>> resolution) {
    const BackendProfile* best = nullptr;
    for(const auto& profile : BACKEND_PROFILES) {
        if(profile.algorithm != Depth::Algorithm::STEREO) {
            continue;
        }
        if(resolution.has_value() && !resolutionFits(profile, *resolution)) {
            continue;
        }
        if(best == nullptr || profile.maxFps > best->maxFps) {
            best = &profile;
        }
    }
    if(best != nullptr) {
        return std::get<StereoDepth::PresetMode>(best->config);
    }
    return std::nullopt;
}

StereoDepth::PresetMode resolveStereoPreset(float requiredFps, std::optional<std::pair<uint32_t, uint32_t>> resolution) {
    if(const auto preset = pickStereoPreset(requiredFps, resolution)) {
        return *preset;
    }
    if(const auto preset = pickFastestStereoPreset(resolution)) {
        return *preset;
    }
    return StereoDepth::PresetMode::FAST_ACCURACY;
}

}  // namespace

Depth::Depth() : DeviceNodeGroup(nullptr) {}

std::shared_ptr<Depth> Depth::build(std::optional<float> fps) {
    requireNotBuilt("Depth::build(fps)");
    stereoOutputFps_ = fps;
    return std::static_pointer_cast<Depth>(shared_from_this());
}

std::shared_ptr<Depth> Depth::build(Algorithm algorithm, std::optional<float> fps) {
    return build(algorithm, fps, std::nullopt);
}

std::shared_ptr<Depth> Depth::build(Algorithm algorithm, std::optional<float> fps, std::optional<std::pair<uint32_t, uint32_t>> size) {
    requireNotBuilt("Depth::build(algorithm, fps, size)");
    algorithmOverride_ = algorithm;
    stereoOutputFps_ = fps;
    sizeOverride_ = size;
    configOverride_.reset();
    return std::static_pointer_cast<Depth>(shared_from_this());
}

std::shared_ptr<Depth> Depth::build(Algorithm algorithm, Config config, std::optional<float> fps, std::optional<std::pair<uint32_t, uint32_t>> size) {
    requireNotBuilt("Depth::build(algorithm, config, fps, size)");
    algorithmOverride_ = algorithm;
    configOverride_ = std::move(config);
    stereoOutputFps_ = fps;
    sizeOverride_ = size;
    return std::static_pointer_cast<Depth>(shared_from_this());
}

Node::Output& Depth::depth() {
    if(!graphBuilt_) {
        buildInternal();
    }
    DAI_CHECK_V(depthOut_ != nullptr, "Depth backend output missing.");
    return *depthOut_;
}

Node::Output& Depth::confidence() {
    if(!graphBuilt_) {
        buildInternal();
    }
    DAI_CHECK_V(confidenceOut_ != nullptr, "Depth backend confidence output missing.");
    return *confidenceOut_;
}

bool Depth::hasRectifiedOutputs() {
    if(!graphBuilt_) {
        buildInternal();
    }
    DAI_CHECK_V(graphBuilt_, "Depth: attach the node to a pipeline with a device before querying rectified outputs.");
    return rectifiedLeftOut_ != nullptr && rectifiedRightOut_ != nullptr;
}

Node::Output& Depth::rectifiedLeft() {
    DAI_CHECK_V(hasRectifiedOutputs(),
                "Depth: rectified outputs are unavailable for the {} backend. Select a stereo-based algorithm if a rectified pair is required.",
                algorithmName(resolved_.algorithm));
    return *rectifiedLeftOut_;
}

Node::Output& Depth::rectifiedRight() {
    DAI_CHECK_V(hasRectifiedOutputs(),
                "Depth: rectified outputs are unavailable for the {} backend. Select a stereo-based algorithm if a rectified pair is required.",
                algorithmName(resolved_.algorithm));
    return *rectifiedRightOut_;
}

std::shared_ptr<Depth> Depth::setAlgorithm(Algorithm algorithm) {
    requireNotBuilt("Depth::setAlgorithm");
    algorithmOverride_ = algorithm;
    return std::static_pointer_cast<Depth>(shared_from_this());
}

std::shared_ptr<Depth> Depth::setConfig(Config config) {
    requireNotBuilt("Depth::setConfig");
    configOverride_ = std::move(config);
    return std::static_pointer_cast<Depth>(shared_from_this());
}

std::shared_ptr<Depth> Depth::setStereoPair(std::optional<StereoPair> stereoPair) {
    requireNotBuilt("Depth::setStereoPair");
    if(stereoPair) {
        DAI_CHECK_V(stereoPair->left != CameraBoardSocket::AUTO && stereoPair->right != CameraBoardSocket::AUTO && stereoPair->left != stereoPair->right,
                    "Depth: stereo pair requires two distinct, explicit camera sockets.");
    }
    stereoPairOverride_ = stereoPair;
    return std::static_pointer_cast<Depth>(shared_from_this());
}

std::optional<StereoPair> Depth::getRequestedStereoPair() const {
    return stereoPairOverride_;
}

std::optional<StereoPair> Depth::getResolvedStereoPair() const {
    return resolvedStereoPair_;
}

std::shared_ptr<Depth> Depth::setAlignTo(Node::Output& alignTo) {
    requireNotBuilt("Depth::setAlignTo");
    alignToOutput_ = &alignTo;
    return std::static_pointer_cast<Depth>(shared_from_this());
}

void Depth::requireNotBuilt(const char* method) const {
    DAI_CHECK_V(!graphBuilt_, "{} must be called before the graph is wired (before first output access or hasRectifiedOutputs() call).", method);
}

StereoPair Depth::selectStereoPair(const std::vector<StereoPair>& pairs, const std::optional<StereoPair>& requested) {
    DAI_CHECK_V(!pairs.empty(), "Device has no stereo camera pair for Depth node.");
    if(!requested) {
        return pairs.front();
    }
    const auto selected =
        std::find_if(pairs.begin(), pairs.end(), [&](const StereoPair& pair) { return pair.left == requested->left && pair.right == requested->right; });
    DAI_CHECK_V(selected != pairs.end(), "Depth: requested stereo camera pair is not reported by Device::getStereoPairs().");
    return *selected;
}

std::vector<Depth::Algorithm> Depth::getSupportedAlgorithms(const std::shared_ptr<Device>& device) {
    DAI_CHECK_V(device != nullptr, "Depth::getSupportedAlgorithms requires a device.");
    const bool hasStereoPair = !device->getStereoPairs().empty();
    const bool hasTof = cameraFeaturesIncludeTof(device->getConnectedCameraFeatures());
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    auto supportedModels = isRvc4 && hasStereoPair ? device->getSupportedDeviceModels() : std::vector<DeviceModelZoo>{};
    const bool hasNasModel = isModelSupportedByDevice(DEFAULT_NAS_NEURAL_MODEL, supportedModels);
    const bool hasFusionModels = isModelSupportedByDevice(DeviceModelZoo::NEURAL_DEPTH_MEDIUM, supportedModels)
                                 && isModelSupportedByDevice(DeviceModelZoo::TOF_NEURAL_FUSION_672X804, supportedModels);
    supportedModels.erase(std::remove_if(supportedModels.begin(),  // Must run after the composite-backend checks above: keeps only NeuralDepth models
                                         supportedModels.end(),
                                         [](DeviceModelZoo model) {
                                             return !findBackendProfile([model](const BackendProfile& profile) {
                                                 return profile.algorithm == Algorithm::NEURAL && std::get<DeviceModelZoo>(profile.config) == model;
                                             });
                                         }),
                          supportedModels.end());

    std::vector<Algorithm> supported;
    if(hasStereoPair) {
        supported.push_back(Algorithm::STEREO);
    }
    if(hasStereoPair && isRvc4 && device->isNeuralDepthSupported()) {
        if(!supportedModels.empty()) {
            supported.push_back(Algorithm::NEURAL);
        }
        if(hasNasModel) {
            supported.push_back(Algorithm::NEURAL_ASSISTED_STEREO);
        }
    }
    if(hasStereoPair && isRvc4 && device->isGpuStereoSupported()) {
        supported.push_back(Algorithm::GPU_STEREO);
    }
    if(hasTof) {
        supported.push_back(Algorithm::TOF);
    }
    if(isRvc4 && hasStereoPair && hasTof && hasFusionModels) {
        supported.push_back(Algorithm::TOF_STEREO_FUSION);
    }

    return supported;
}

Depth::Algorithm Depth::getDefaultAlgorithm(const std::shared_ptr<Device>& device) {
    DAI_CHECK_V(device != nullptr, "Depth::getDefaultAlgorithm requires a device.");
    const auto supported = getSupportedAlgorithms(device);
    const auto platform = device->getPlatform();
    const bool isRvc4 = platform == Platform::RVC4;
    std::optional<std::pair<uint32_t, uint32_t>> resolution;
    if(!supportsAlgorithm(supported, Algorithm::TOF) || (isRvc4 && supportsAlgorithm(supported, Algorithm::STEREO))) {
        resolution = sizeFromDeviceFeatures(device, requireFirstStereoPair(device));
    }
    const auto models = isRvc4 ? device->getSupportedDeviceModels() : std::vector<DeviceModelZoo>{};
    return selectBackend(platform, resolution, DEFAULT_TARGET_FPS, supported, models, false, false, 0.f, deviceOsVersion(device)).algorithm;
}

std::optional<Version> Depth::deviceOsVersion(const std::shared_ptr<Device>& device) {
    if(device->getPlatform() != Platform::RVC4) {
        return std::nullopt;
    }
    try {
        return Version(device->getOSVersion());
    } catch(const std::exception& ex) {
        logger::debug("Depth: Could not read device OS version: {}", ex.what());
        return std::nullopt;
    }
}

bool Depth::exceedsStereoDepthMaxResolution(uint32_t width, uint32_t height) {
    const auto [maxWidth, maxHeight] = maxResolutionForAlgorithm(Algorithm::STEREO);
    return width > maxWidth || height > maxHeight;
}

std::optional<float> Depth::profileFpsLimit(Algorithm algorithm,
                                            const Config& config,
                                            std::pair<uint32_t, uint32_t> resolution,
                                            const std::optional<Version>& osVersion) {
    std::optional<float> limit;
    for(const auto& profile : BACKEND_PROFILES) {
        if(profile.algorithm != algorithm || !resolutionFits(profile, resolution)) continue;
        if(algorithm != Algorithm::STEREO && profile.config != config) continue;  // RVC4 maps every StereoDepth preset to profiled settings
        limit = std::max(limit.value_or(0.f), profileMaxFps(profile, osVersion));
    }
    return limit;
}

Depth::Selection Depth::selectBackend(Platform platform,
                                      std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                      float targetFps,
                                      std::vector<Algorithm> supportedAlgorithms,
                                      const std::vector<DeviceModelZoo>& modelFilter,
                                      bool fpsPinned,
                                      bool allowAnyNeuralSize,
                                      float cameraFps,
                                      const std::optional<Version>& osVersion) {
    if(supportsAlgorithm(supportedAlgorithms, Algorithm::TOF) && (platform != Platform::RVC4 || !supportsAlgorithm(supportedAlgorithms, Algorithm::STEREO))) {
        return {Algorithm::TOF, std::monostate{}};
    }
    if(platform != Platform::RVC4) {
        return {Algorithm::STEREO, resolveStereoPreset(targetFps * SELECTION_FPS_SAFETY_MARGIN, resolution)};
    }

    targetFps = targetFpsWithDefault(targetFps);
    const bool cameraTooFastForNas = fpsPinned && cameraFps > targetFps;
    const bool nasFitsRequest =
        cameraTooFastForNas && findBackendProfile([&](const BackendProfile& profile) {
                                   return profile.algorithm == Algorithm::NEURAL_ASSISTED_STEREO
                                          && profileMatches(profile, supportedAlgorithms, modelFilter, targetFps, resolution, osVersion);
                               }).has_value();
    const auto sizeProfile = fpsPinned ? findBackendProfile([&](const BackendProfile& profile) {
        const bool ignoreSize = allowAnyNeuralSize && profile.algorithm == Algorithm::NEURAL;
        return profileMatches(profile, supportedAlgorithms, modelFilter, 0.f, ignoreSize ? std::nullopt : resolution, osVersion);
    })
                                       : std::nullopt;
    if(targetFps > DEFAULT_NAS_MAX_FPS || cameraTooFastForNas) {
        supportedAlgorithms.erase(std::remove(supportedAlgorithms.begin(), supportedAlgorithms.end(), Algorithm::NEURAL_ASSISTED_STEREO),
                                  supportedAlgorithms.end());
    }

    const float requiredFps = fpsPinned ? targetFps : targetFps * SELECTION_FPS_SAFETY_MARGIN;  // the margin applies only to inferred FPS
    const auto scan = [&](bool anyNeuralSize) {
        return findBackendProfile([&](const BackendProfile& profile) {
            const bool ignoreSize = anyNeuralSize && profile.algorithm == Algorithm::NEURAL;
            return profileMatches(profile, supportedAlgorithms, modelFilter, requiredFps, ignoreSize ? std::nullopt : resolution, osVersion);
        });
    };
    auto picked = scan(false);
    if(!picked && allowAnyNeuralSize) {
        picked = scan(true);
    }
    if(picked) {
        return {picked->algorithm, picked->config};
    }

    DAI_CHECK_V(!fpsPinned || !resolution || sizeProfile,
                "Depth: no available algorithm supports processing size {}x{} with the supported model catalog. Pass a supported processing size to build().",
                resolution ? resolution->first : 0,
                resolution ? resolution->second : 0);
    DAI_CHECK_V(
        !fpsPinned,
        "Depth: no available algorithm can serve the requested {} FPS at processing size {}x{}.{}",
        targetFps,
        resolution.has_value() ? resolution->first : 0,
        resolution.has_value() ? resolution->second : 0,
        nasFitsRequest
            ? fmt::format(" NAS supports this size and FPS, but an existing camera is configured at {} FPS. Configure both cameras at {} FPS to use NAS.",
                          cameraFps,
                          targetFps)
            : " Try a lower FPS or a smaller processing size.");

    if(resolution.has_value()) {
        if(const auto best = pickHighestFpsForResolution(*resolution, supportedAlgorithms, modelFilter, osVersion)) {
            return {best->algorithm, best->config};
        }
    }

    if(supportsAlgorithm(supportedAlgorithms, Algorithm::STEREO)) {
        if(const auto preset = pickFastestStereoPreset(resolution)) {
            return {Algorithm::STEREO, *preset};
        }
        return {Algorithm::STEREO, StereoDepth::PresetMode::FAST_ACCURACY};
    }
    DAI_CHECK_V(false,
                "Depth: no available algorithm can serve the requested resolution {}x{} with the supported model catalog.",
                resolution.has_value() ? resolution->first : 0,
                resolution.has_value() ? resolution->second : 0);
}

std::optional<std::pair<uint32_t, uint32_t>> Depth::resolveWiring(const std::shared_ptr<Device>& device, Pipeline& pipeline) {
    const auto platform = device->getPlatform();
    const bool isRvc4 = platform == Platform::RVC4;

    DAI_CHECK_V(!isRvc4 || !stereoOutputFps_ || (std::isfinite(*stereoOutputFps_) && *stereoOutputFps_ > 0.f),
                "Depth: requested FPS must be positive and finite (got {}).",
                stereoOutputFps_.value_or(0.f));

    const auto supportedModels = isRvc4 ? device->getSupportedDeviceModels() : std::vector<DeviceModelZoo>{};  // getSupportedDeviceModels() is RVC4-only
    const auto supported = getSupportedAlgorithms(device);

    if(configOverride_) {
        validateExplicitConfig(algorithmOverride_, *configOverride_, supported, supportedModels);
        resolved_ = {algorithmOverride_, *configOverride_};
    } else if(algorithmOverride_ != Algorithm::AUTO) {
        DAI_CHECK_V(supportsAlgorithm(supported, algorithmOverride_), "Depth algorithm {} is not supported on this device.", algorithmName(algorithmOverride_));
    }

    if(!isRvc4 || algorithmOverride_ == Algorithm::TOF || (!supportsAlgorithm(supported, Algorithm::STEREO) && supportsAlgorithm(supported, Algorithm::TOF))) {
        if(!configOverride_) {
            const Algorithm chosen =
                (algorithmOverride_ == Algorithm::AUTO) ? selectBackend(platform, std::nullopt, DEFAULT_TARGET_FPS, supported).algorithm : algorithmOverride_;
            Config config = std::monostate{};
            if(chosen == Algorithm::STEREO) {
                const auto pair = selectStereoPair(device->getStereoPairs(), stereoPairOverride_);
                const auto [left, right] = findCamerasForPair(pipeline, pair, device);
                const auto inputs = gatherWiringInputs(device, pair, left, right, stereoOutputFps_, sizeOverride_);
                if(inputs.resolution) {
                    validateStereoDepthResolution(inputs.resolution->first, inputs.resolution->second);
                }
                config = resolveStereoPreset(inputs.targetFps * SELECTION_FPS_SAFETY_MARGIN, inputs.resolution);
            }
            resolved_ = {chosen, config};
        } else if(resolved_.algorithm == Algorithm::STEREO && sizeOverride_) {
            validateStereoDepthResolution(sizeOverride_->first, sizeOverride_->second);
        }
        return sizeOverride_;
    }

    const auto pair = selectStereoPair(device->getStereoPairs(), stereoPairOverride_);
    const auto [left, right] = findCamerasForPair(pipeline, pair, device);
    const auto inputs = gatherWiringInputs(device, pair, left, right, stereoOutputFps_, sizeOverride_);
    const float targetFps = inputs.targetFps;
    const auto& resolution = inputs.resolution;
    const bool fpsPinned = stereoOutputFps_.has_value();
    const auto osVersion = deviceOsVersion(device);

    if(!configOverride_ && (algorithmOverride_ == Algorithm::AUTO || (algorithmOverride_ == Algorithm::NEURAL && fpsPinned))) {
        const bool isAuto = algorithmOverride_ == Algorithm::AUTO;
        const bool allowAnyNeuralSize = fpsPinned && (!isAuto || !sizeOverride_);
        const float cameraFps = isAuto ? std::max(pinnedCameraFps(left), pinnedCameraFps(right)) : 0.f;
        resolved_ = selectBackend(platform,
                                  resolution,
                                  targetFps,
                                  isAuto ? supported : std::vector{Algorithm::NEURAL},
                                  supportedModels,
                                  fpsPinned,
                                  allowAnyNeuralSize,
                                  cameraFps,
                                  osVersion);
    } else if(!configOverride_) {
        resolved_ = {algorithmOverride_, std::monostate{}};
        const float marginFps = targetFps * SELECTION_FPS_SAFETY_MARGIN;
        if(algorithmOverride_ == Algorithm::NEURAL) {
            resolved_.config = pickNeuralModel(marginFps, resolution, supportedModels, osVersion).value_or(DEFAULT_NEURAL_DEPTH_MODEL);
        } else if(algorithmOverride_ == Algorithm::STEREO) {
            resolved_.config = resolveStereoPreset(fpsPinned ? targetFps : marginFps, resolution);
        }
    }

    auto processingResolution = resolution;
    if(resolved_.algorithm == Algorithm::NEURAL) {
        const auto inputSize = NeuralDepth::getInputSize(neuralModelFromConfig(resolved_.config));
        processingResolution = std::make_pair(static_cast<uint32_t>(inputSize.first), static_cast<uint32_t>(inputSize.second));
    }
    DAI_CHECK_V(processingResolution || resolved_.algorithm == Algorithm::TOF_STEREO_FUSION,
                "Depth: no valid full resolution configuration found for the stereo cameras; specify a processing size.");
    if(processingResolution) {
        const auto [width, height] = *processingResolution;
        DAI_CHECK_V(width > 0 && height > 0, "Depth: processing width and height must be positive.");
        if(resolved_.algorithm == Algorithm::STEREO) validateStereoDepthResolution(width, height);
        const bool checkSize = (resolved_.algorithm == Algorithm::STEREO || resolved_.algorithm == Algorithm::GPU_STEREO)
                               && algorithmOverride_ != Algorithm::AUTO && (!configOverride_ || fpsPinned);
        if(checkSize && !anyProfileFits(resolved_.algorithm, *processingResolution)) {
            const auto [maxW, maxH] = maxResolutionForAlgorithm(resolved_.algorithm);
            DAI_CHECK_V(resolved_.algorithm == Algorithm::STEREO && configOverride_,
                        "Depth: processing size {}x{} is not supported by {} (largest profile: {}x{}); pass a smaller size to build().",
                        width,
                        height,
                        algorithmName(resolved_.algorithm),
                        maxW,
                        maxH);
            pimpl->logger->warn("Depth: STEREO is not verified at processing size {}x{} (largest profile: {}x{}).", width, height, maxW, maxH);
        }
    }
    if(fpsPinned) {
        for(const auto& camera : {left, right}) {
            if(camera) {
                DAI_CHECK_V(camera->properties.fps == CameraProperties::AUTO || camera->properties.fps >= *stereoOutputFps_,
                            "Depth: camera {} FPS ({}) must not be below requested depth FPS ({}).",
                            camera == left ? "left" : "right",
                            camera->properties.fps,
                            *stereoOutputFps_);
            }
        }
    }

    if(fpsPinned && processingResolution && resolved_.algorithm != Algorithm::NEURAL_ASSISTED_STEREO) {
        const auto limit = profileFpsLimit(resolved_.algorithm, resolved_.config, *processingResolution, osVersion);
        if(limit && *limit < *stereoOutputFps_) {
            const auto [width, height] = *processingResolution;
            const bool hasConfig = !std::holds_alternative<std::monostate>(resolved_.config);
            const auto backend = std::string(algorithmName(resolved_.algorithm)) + (hasConfig ? std::string(" ") + configName(resolved_.config) : "");
            DAI_CHECK_V(resolved_.algorithm == Algorithm::STEREO,
                        "Depth: {} cannot serve the requested {} FPS at {}x{}; its profile limit at that size is {} FPS.",
                        backend,
                        *stereoOutputFps_,
                        width,
                        height,
                        *limit);
            pimpl->logger->warn("Depth: {} is verified only up to {} FPS at {}x{}; the requested {} FPS may not be reached.",
                                backend,
                                *limit,
                                width,
                                height,
                                *stereoOutputFps_);
        }
    }
    return processingResolution;
}

std::pair<uint32_t, uint32_t> Depth::nasCameraSize(std::pair<uint32_t, uint32_t> requested, DeviceModelZoo model) {
    const auto [modelWidth, modelHeight] = NeuralDepth::getInputSize(model);
    uint32_t width = std::max(requested.first, static_cast<uint32_t>(modelWidth));
    uint32_t height = std::max(requested.second, static_cast<uint32_t>(modelHeight));
    if(width % NAS_STEREO_WIDTH_ALIGNMENT != 0) {
        const uint32_t alignedWidth = (width + NAS_STEREO_WIDTH_ALIGNMENT - 1) / NAS_STEREO_WIDTH_ALIGNMENT * NAS_STEREO_WIDTH_ALIGNMENT;
        height = static_cast<uint32_t>((static_cast<uint64_t>(height) * alignedWidth + width - 1) / width);
        width = alignedWidth;
    }
    return {width, (height + NAS_STEREO_HEIGHT_ALIGNMENT - 1) / NAS_STEREO_HEIGHT_ALIGNMENT * NAS_STEREO_HEIGHT_ALIGNMENT};
}

Depth::StereoWiring Depth::ensureStereoOutputs(Pipeline& pipeline,
                                               const StereoPair& pair,
                                               std::optional<std::pair<uint32_t, uint32_t>> frameSize,
                                               const std::optional<float>& fps,
                                               std::optional<ImgFrame::Type> type) {
    auto [left, right] = findCamerasForPair(pipeline, pair, device);
    const bool stereoCamerasPreexist = left && right;

    if(!left) {  // pipeline.create<Camera>() without a device binds the camera to the master device
        left = (device ? pipeline.create<Camera>(device) : pipeline.create<Camera>())->build(pair.left);
    }
    if(!right) {
        right = (device ? pipeline.create<Camera>(device) : pipeline.create<Camera>())->build(pair.right);
    }

    std::optional<std::pair<uint32_t, uint32_t>> outputSize = frameSize;
    if(stereoCamerasPreexist && !frameSize.has_value()) {
        if(const auto existingSize = sizeFromExistingCameras(left, right)) {
            outputSize = existingSize;
        }
    }
    const std::optional<float>& outputFps = fps;

    Node::Output* lo = nullptr;
    Node::Output* ro = nullptr;
    if(outputSize) {
        lo = left->requestOutput(*outputSize, type, ImgResizeMode::CROP, outputFps);
        ro = right->requestOutput(*outputSize, type, ImgResizeMode::CROP, outputFps);
        DAI_CHECK_V(lo != nullptr && ro != nullptr, "Camera stereo output request failed.");
    } else {
        lo = left->requestFullResolutionOutput(type, outputFps, false);
        ro = right->requestFullResolutionOutput(type, outputFps, false);
        DAI_CHECK_V(lo != nullptr && ro != nullptr, "Camera full-resolution stereo output request failed.");
    }

    const auto resolution = outputSize ? *outputSize : std::make_pair(left->getMaxRequestedWidth(), left->getMaxRequestedHeight());
    DAI_CHECK_V(resolution.first > 0 && resolution.second > 0, "Depth: failed to determine wired stereo resolution.");
    const float maxCameraFps = std::max(left->getMaxRequestedFps(), right->getMaxRequestedFps());
    return {lo, ro, resolution, maxCameraFps};
}

void Depth::wireAlignment(Algorithm active, const std::shared_ptr<Device>& device) {
    if(alignToOutput_ == nullptr) {
        return;
    }
    DAI_CHECK_V(depthOut_ != nullptr, "Depth: cannot align an unbound depth output.");

    const bool isRvc4 = device->getPlatform() == Platform::RVC4;

    if(!isRvc4 && active == Algorithm::STEREO) {
        alignToOutput_->link((*stereoBackend_)->inputAlignTo);
        return;
    }

    imageAlignBackend_ = std::make_unique<Subnode<ImageAlign>>(*this, "imageAlign");  // RVC2 has no hardware ImageAlign path for these backends: run on host
    if(!isRvc4) {
        (*imageAlignBackend_)->setRunOnHost(true);
    }
    depthOut_->link((*imageAlignBackend_)->input);
    alignToOutput_->link((*imageAlignBackend_)->inputAlignTo);
    depthOut_ = &(*imageAlignBackend_)->outputAligned;
}

void Depth::buildInternal() {
    if(graphBuilt_) {
        return;
    }
    if(parent.lock() == nullptr) {
        return;
    }

    Pipeline pipeline = getParentPipeline();
    const auto device = getDevice();
    DAI_CHECK_V(device != nullptr,
                "Depth node requires a device (set on create, when added to a pipeline with a default device, or from pipeline at first wiring).");

    const auto processingResolution = resolveWiring(device, pipeline);
    const Algorithm active = resolved_.algorithm;
    const auto stereoPair = active == Algorithm::TOF ? std::nullopt : std::make_optional(selectStereoPair(device->getStereoPairs(), stereoPairOverride_));

    std::optional<float> wiredFps = stereoOutputFps_;
    std::optional<std::pair<uint32_t, uint32_t>> wiredResolution;

    switch(active) {
        case Algorithm::AUTO:
            DAI_CHECK_V(false, "Depth: AUTO must be resolved before wiring.");
            break;
        case Algorithm::TOF:
            tofBackend_ = ToF::create(device);
            add(tofBackend_);
            tofBackend_->build(CameraBoardSocket::AUTO, ToFConfig::Profile::MID_RANGE, stereoOutputFps_);
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
            depthOut_ = &tofBackend_->tofBaseNode.depth;
            confidenceOut_ = &tofBackend_->tofBaseNode.confidence;
#else
            depthOut_ = &tofBackend_->depth;
            confidenceOut_ = &tofBackend_->confidence;
#endif
            break;
        case Algorithm::TOF_STEREO_FUSION: {
            DAI_CHECK_V(stereoPair.has_value(), "Depth: a stereo algorithm needs a stereo pair.");
            const auto& pair = *stereoPair;
            auto [left, right] = findCamerasForPair(pipeline, pair, device);
            float fps = gatherWiringInputs(device, pair, left, right, stereoOutputFps_, sizeOverride_).targetFps;
            if(!stereoOutputFps_) {
                for(const auto& camera : {left, right}) {
                    if(camera && camera->properties.fps != CameraProperties::AUTO) {
                        fps = std::min(fps, camera->properties.fps);
                    }
                }
            }
            if(!left) left = pipeline.create<Camera>(device)->build(pair.left, std::nullopt, fps);
            if(!right) right = pipeline.create<Camera>(device)->build(pair.right, std::nullopt, fps);
            tofStereoFusionBackend_ = beta::node::ToFStereoFusion::create(device);
            add(tofStereoFusionBackend_);
            tofStereoFusionBackend_->build(left, right, fps);
            depthOut_ = &tofStereoFusionBackend_->depth;
            confidenceOut_ = &tofStereoFusionBackend_->confidence;
            rectifiedLeftOut_ = &tofStereoFusionBackend_->neuralDepth->rectification->output1;
            rectifiedRightOut_ = &tofStereoFusionBackend_->neuralDepth->rectification->output2;
            wiredResolution = {left->getMaxRequestedWidth(), left->getMaxRequestedHeight()};
            wiredFps = fps;
            break;
        }
        case Algorithm::NEURAL_ASSISTED_STEREO: {
            DAI_CHECK_V(stereoPair.has_value(), "Depth: a stereo algorithm needs a stereo pair.");
            const auto nasModel = neuralModelFromConfig(resolved_.config, DEFAULT_NAS_NEURAL_MODEL);
            const auto nasMaxFps = conservativeNeuralModelMaxFps(nasModel);
            DAI_CHECK_V(nasMaxFps.has_value(), "Depth selected NAS model is not a NeuralDepth model.");
            const float maxFps = *nasMaxFps;
            const auto [left, right] = findCamerasForPair(pipeline, *stereoPair, device);
            const auto inputs = gatherWiringInputs(device, *stereoPair, left, right, stereoOutputFps_, sizeOverride_);
            const bool explicitFps = stereoOutputFps_.has_value();
            DAI_CHECK_V(!explicitFps || *stereoOutputFps_ <= maxFps,
                        "Depth: NAS with model {} runs at most {} FPS (requested {} FPS).",
                        deviceModelZooName(nasModel),
                        maxFps,
                        inputs.targetFps);
            const float cameraFpsLimit = explicitFps ? *stereoOutputFps_ : maxFps;
            for(const auto& camera : {left, right}) {  // cameras drop frames independently, so faster left and right may never sync and NAS stalls
                const float cameraFps = pinnedCameraFps(camera);
                DAI_CHECK_V(cameraFps <= cameraFpsLimit,
                            "Depth: NAS with model {} needs camera and output FPS of at most {} (the Depth FPS, or the model maximum when none is set), but "
                            "camera {} or one of its outputs runs at {} FPS.",
                            deviceModelZooName(nasModel),
                            cameraFpsLimit,
                            toString(camera->getBoardSocket()),
                            cameraFps);
            }
            if(!explicitFps && inputs.targetFps > maxFps) {
                pimpl->logger->warn(
                    "Depth: NAS camera FPS lowered from {} to {}, the maximum for model {}.", inputs.targetFps, maxFps, deviceModelZooName(nasModel));
                wiredFps = maxFps;
            }
            auto size = inputs.resolution;
            if(size) {
                const auto requested = *size;
                size = nasCameraSize(requested, nasModel);
                const auto [maxW, maxH] = maxResolutionForAlgorithm(Algorithm::NEURAL_ASSISTED_STEREO);
                DAI_CHECK_V(anyProfileFits(Algorithm::NEURAL_ASSISTED_STEREO, requested) && anyProfileFits(Algorithm::NEURAL_ASSISTED_STEREO, *size),
                            "Depth: NAS does not support processing size {}x{} (required camera size {}x{}). Its maximum supported size is {}x{}. Pass a "
                            "smaller processing size to build().",
                            requested.first,
                            requested.second,
                            size->first,
                            size->second,
                            maxW,
                            maxH);
                if(*size != requested) {
                    pimpl->logger->warn(
                        "Depth: NAS camera size raised from {}x{} to {}x{} (at least the model input size, width a multiple of {}, height a multiple of {}).",
                        requested.first,
                        requested.second,
                        size->first,
                        size->second,
                        NAS_STEREO_WIDTH_ALIGNMENT,
                        NAS_STEREO_HEIGHT_ALIGNMENT);
                }
            }
            nasBackend_ = std::make_shared<NeuralAssistedStereo>(device);
            add(nasBackend_);
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, size, wiredFps);
            nasBackend_->build(*stereo.left, *stereo.right, nasModel, DEFAULT_NAS_RECTIFY);
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
            depthOut_ = &(*nasBackend_->stereoDepth).depth;
#else
            depthOut_ = &nasBackend_->depth;
#endif
            confidenceOut_ = &(*nasBackend_->stereoDepth).confidenceMap;
            rectifiedLeftOut_ = &nasBackend_->rectification->output1;
            rectifiedRightOut_ = &nasBackend_->rectification->output2;
            wiredResolution = stereo.resolution;
            if((!wiredFps || *wiredFps <= 0.f) && stereo.maxCameraFps > 0.f) {
                wiredFps = stereo.maxCameraFps;
            }
            break;
        }
        case Algorithm::GPU_STEREO: {
            DAI_CHECK_V(stereoPair.has_value(), "Depth: a stereo algorithm needs a stereo pair.");
            gpuStereoBackend_ = std::make_unique<Subnode<GPUStereo>>(*this, "gpuStereo");
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, processingResolution, stereoOutputFps_);
            (*gpuStereoBackend_)->setRectification(true).build(*stereo.left, *stereo.right);
            depthOut_ = &(**gpuStereoBackend_).depth;
            confidenceOut_ = &(**gpuStereoBackend_).confidenceMap;
            auto& rectification = *(*gpuStereoBackend_)->rectification;
            rectifiedLeftOut_ = &rectification->output1;
            rectifiedRightOut_ = &rectification->output2;
            wiredResolution = stereo.resolution;
            if((!wiredFps || *wiredFps <= 0.f) && stereo.maxCameraFps > 0.f) {
                wiredFps = stereo.maxCameraFps;
            }
            break;
        }
        case Algorithm::NEURAL: {
            DAI_CHECK_V(stereoPair.has_value(), "Depth: a stereo algorithm needs a stereo pair.");
            const auto model = neuralModelFromConfig(resolved_.config);
            const auto is = NeuralDepth::getInputSize(model);
            const std::pair<uint32_t, uint32_t> monoSize{static_cast<uint32_t>(is.first), static_cast<uint32_t>(is.second)};
            const auto [leftCamera, rightCamera] = findCamerasForPair(pipeline, *stereoPair, device);
            neuralBackend_ = std::make_unique<Subnode<NeuralDepth>>(*this, "neuralDepth");
            const auto cameraSize = neuralCameraSize(sizeFromDeviceFeatures(device, *stereoPair, leftCamera, rightCamera), monoSize);
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, cameraSize, stereoOutputFps_, ImgFrame::Type::GRAY8);
            (*neuralBackend_)->build(*stereo.left, *stereo.right, model);
            depthOut_ = &(**neuralBackend_).depth;
            confidenceOut_ = &(**neuralBackend_).confidence;
            rectifiedLeftOut_ = &(*neuralBackend_)->rectification->output1;
            rectifiedRightOut_ = &(*neuralBackend_)->rectification->output2;
            wiredResolution = stereo.resolution;
            if((!wiredFps || *wiredFps <= 0.f) && stereo.maxCameraFps > 0.f) {
                wiredFps = stereo.maxCameraFps;
            }
            break;
        }
        case Algorithm::STEREO: {
            DAI_CHECK_V(stereoPair.has_value(), "Depth: a stereo algorithm needs a stereo pair.");
            stereoBackend_ = std::make_unique<Subnode<StereoDepth>>(*this, "stereoDepth");
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, processingResolution, stereoOutputFps_);
            validateStereoDepthResolution(stereo.resolution.first, stereo.resolution.second);
            (*stereoBackend_)->build(*stereo.left, *stereo.right, stereoPresetFromConfig(resolved_.config));
            depthOut_ = &(**stereoBackend_).depth;
            confidenceOut_ = &(**stereoBackend_).confidenceMap;
            rectifiedLeftOut_ = &(**stereoBackend_).rectifiedLeft;
            rectifiedRightOut_ = &(**stereoBackend_).rectifiedRight;
            wiredResolution = stereo.resolution;
            if((!wiredFps || *wiredFps <= 0.f) && stereo.maxCameraFps > 0.f) {
                wiredFps = stereo.maxCameraFps;
            }
            break;
        }
    }

    wireAlignment(active, device);

    if(!wiredFps || *wiredFps <= 0.f) {
        wiredFps = DEFAULT_TARGET_FPS;
    }

    if(active == Algorithm::TOF) {
        pimpl->logger->info("Depth wired: algorithm={}, config={}, fps={:.1f}, resolution=sensor-native",
                            algorithmName(resolved_.algorithm),
                            configName(resolved_.config),
                            *wiredFps);
    } else {
        DAI_CHECK_V(wiredResolution.has_value(), "Depth: missing wired stereo resolution.");
        pimpl->logger->info("Depth wired: algorithm={}, config={}, fps={:.1f}, resolution={}x{}",
                            algorithmName(resolved_.algorithm),
                            configName(resolved_.config),
                            *wiredFps,
                            wiredResolution->first,
                            wiredResolution->second);
    }

    resolvedStereoPair_ = stereoPair;
    graphBuilt_ = true;
}

}  // namespace node
}  // namespace dai
