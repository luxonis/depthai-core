#include "depthai/pipeline/node/Depth.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <optional>
#include <stdexcept>
#include <utility>
#include <variant>

#include "depthai/device/Platform.hpp"
#include "depthai/device/Version.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImageFiltersConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/CameraFeatures.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {

namespace detail {

std::optional<Version> parseDeviceOSVersion(std::string version) {
    if(version.size() > 1 && version.front() == 'r') {
        const auto separator = version.find('-');
        if(separator == std::string::npos || separator == 1 || version.find_first_not_of("0123456789", 1) != separator) return std::nullopt;
        version = version.substr(separator + 1);
    }
    try {
        return Version(version);
    } catch(const std::invalid_argument&) {
        return std::nullopt;
    }
}

}  // namespace detail

namespace node {

namespace {

constexpr DeviceModelZoo DEFAULT_NEURAL_DEPTH_MODEL = DeviceModelZoo::NEURAL_DEPTH_LARGE;
constexpr DeviceModelZoo DEFAULT_NAS_NEURAL_MODEL = DeviceModelZoo::NEURAL_DEPTH_NANO;
constexpr bool DEFAULT_NAS_RECTIFY = true;
constexpr float DEFAULT_TARGET_FPS = 30.f;
constexpr float SELECTION_FPS_SAFETY_MARGIN = 0.9f;
constexpr float NEURAL_TENSOR_COVER_SCALE = 1.4142135f;
constexpr uint32_t STEREO_DEPTH_WIDTH_ALIGNMENT = 16;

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

    noConfig(Depth::Algorithm::NEURAL_ASSISTED_STEREO, 1280, 800, 55.f),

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
            return "NEURAL_DEPTH_EXTRA_LARGE";
        case DeviceModelZoo::NEURAL_DEPTH_768X480:
            return "NEURAL_DEPTH_LARGE";
        case DeviceModelZoo::NEURAL_DEPTH_576X360:
            return "NEURAL_DEPTH_MEDIUM";
        case DeviceModelZoo::NEURAL_DEPTH_480X300:
            return "NEURAL_DEPTH_SMALL";
        case DeviceModelZoo::NEURAL_DEPTH_384X240:
            return "NEURAL_DEPTH_NANO";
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
        case Depth::Algorithm::GPU_STEREO:
        case Depth::Algorithm::TOF:
        case Depth::Algorithm::TOF_STEREO_FUSION:
            DAI_CHECK_V(std::holds_alternative<std::monostate>(config), "Depth config for {} must be empty (std::monostate).", algorithmName(algorithm));
            break;
        case Depth::Algorithm::AUTO:
            break;
    }
}

DeviceModelZoo neuralModelFromConfig(const Depth::Config& config) {
    if(const auto* m = std::get_if<DeviceModelZoo>(&config)) {
        return *m;
    }
    return DEFAULT_NEURAL_DEPTH_MODEL;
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
                    std::optional<std::pair<uint32_t, uint32_t>> resolution) {
    if(!supportsAlgorithm(supportedAlgorithms, profile.algorithm)) {
        return false;
    }
    if(profile.maxFps < requiredFps) {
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
                                                          const std::vector<DeviceModelZoo>& modelFilter) {
    std::optional<BackendProfile> best;
    for(const auto& profile : BACKEND_PROFILES) {
        if(!supportsAlgorithm(supportedAlgorithms, profile.algorithm)) continue;
        if(!profilePassesModelFilter(profile, modelFilter)) continue;
        if(!resolutionFits(profile, resolution)) continue;
        if(!best || profile.maxFps > best->maxFps) {
            best = profile;
        }
    }
    return best;
}

std::optional<DeviceModelZoo> pickNeuralModel(float requiredFps,
                                              std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                              const std::vector<DeviceModelZoo>& modelFilter) {
    const auto picked = findBackendProfile([&](const BackendProfile& profile) {
        return profile.algorithm == Depth::Algorithm::NEURAL && profile.maxFps >= requiredFps && profilePassesModelFilter(profile, modelFilter)
               && (!resolution.has_value() || resolutionFits(profile, *resolution));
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

std::optional<std::pair<uint32_t, uint32_t>> sizeFromFixedSensorModes(const std::shared_ptr<Camera>& left, const std::shared_ptr<Camera>& right) {
    if(!left || !right || left->properties.resolutionWidth <= 0 || right->properties.resolutionWidth <= 0) {
        return std::nullopt;
    }
    return std::make_pair(std::min(left->getMaxWidth(), right->getMaxWidth()), std::min(left->getMaxHeight(), right->getMaxHeight()));
}

std::optional<std::pair<uint32_t, uint32_t>> sizeFromDeviceFeatures(const std::shared_ptr<Device>& device,
                                                                    const StereoPair& pair,
                                                                    bool useDefaultFullResolution = false) {
    const auto features = device->getConnectedCameraFeatures();
    bool missingFullResolutionMode = false;
    auto findSocket = [&](CameraBoardSocket socket) -> std::optional<std::pair<uint32_t, uint32_t>> {
        for(const auto& f : features) {
            if(f.socket == socket && f.width > 0 && f.height > 0) {
                if(useDefaultFullResolution) {
                    const auto size = utility::findDefaultFullResolutionSize(f);
                    if(!size) missingFullResolutionMode = true;
                    return size;
                }
                return std::make_pair(static_cast<uint32_t>(f.width), static_cast<uint32_t>(f.height));
            }
        }
        return std::nullopt;
    };
    const auto leftSize = findSocket(pair.left);
    const auto rightSize = findSocket(pair.right);
    if(missingFullResolutionMode) return std::nullopt;
    if(!leftSize && !rightSize) return std::nullopt;
    if(leftSize && !rightSize) return leftSize;
    if(rightSize && !leftSize) return rightSize;
    return std::make_pair(std::min(leftSize->first, rightSize->first), std::min(leftSize->second, rightSize->second));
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
    WiringInputs inputs{};
    inputs.targetFps = stereoOutputFps.value_or(0.f);
    if(inputs.targetFps <= 0.f && left && right) {
        inputs.targetFps = std::max(left->getMaxRequestedFps(), right->getMaxRequestedFps());
    }
    inputs.targetFps = targetFpsWithDefault(inputs.targetFps);

    inputs.resolution = sizeOverride;
    if(!inputs.resolution) {
        // An explicit RVC4 FPS follows the camera sensor mode, not the size of other outputs such as previews.
        const bool ignoreOtherOutputs = stereoOutputFps && device->getPlatform() == Platform::RVC4;
        inputs.resolution = ignoreOtherOutputs ? sizeFromFixedSensorModes(left, right) : sizeFromExistingCameras(left, right);
    }
    if(!inputs.resolution) {
        inputs.resolution = sizeFromDeviceFeatures(device, pair, device->getPlatform() == Platform::RVC4);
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

StereoDepth::PresetMode resolveStereoPreset(float targetFps, std::optional<std::pair<uint32_t, uint32_t>> resolution, bool requireExactFps = false) {
    const float requiredFps = requireExactFps ? targetFps : targetFps * SELECTION_FPS_SAFETY_MARGIN;
    if(const auto preset = pickStereoPreset(requiredFps, resolution)) {
        return *preset;
    }
    if(const auto preset = pickFastestStereoPreset(resolution)) {
        return *preset;
    }
    return StereoDepth::PresetMode::FAST_ACCURACY;
}

std::vector<DeviceModelZoo> fetchSupportedModels(const std::shared_ptr<Device>& device) {
    return device->getPlatform() == Platform::RVC4 ? device->getSupportedDeviceModels() : std::vector<DeviceModelZoo>{};
}

std::vector<Depth::Algorithm> supportedAlgorithmsFor(const std::shared_ptr<Device>& device, const std::vector<DeviceModelZoo>& supportedModels) {
    const bool hasStereoPair = !device->getStereoPairs().empty();
    const bool hasTof = cameraFeaturesIncludeTof(device->getConnectedCameraFeatures());
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    const bool hasNasModel = isModelSupportedByDevice(DEFAULT_NAS_NEURAL_MODEL, supportedModels);
    const bool hasFusionModels = isModelSupportedByDevice(DeviceModelZoo::NEURAL_DEPTH_MEDIUM, supportedModels)
                                 && isModelSupportedByDevice(DeviceModelZoo::TOF_NEURAL_FUSION_672X804, supportedModels);
    const bool hasNeuralModel = std::any_of(BACKEND_PROFILES.begin(), BACKEND_PROFILES.end(), [&](const BackendProfile& profile) {
        return profile.algorithm == Depth::Algorithm::NEURAL && isModelSupportedByDevice(std::get<DeviceModelZoo>(profile.config), supportedModels);
    });

    std::vector<Depth::Algorithm> supported;
    if(hasStereoPair) {
        supported.push_back(Depth::Algorithm::STEREO);
    }
    if(hasStereoPair && isRvc4 && device->isNeuralDepthSupported()) {
        if(hasNeuralModel) {
            supported.push_back(Depth::Algorithm::NEURAL);
        }
        if(hasNasModel) {
            supported.push_back(Depth::Algorithm::NEURAL_ASSISTED_STEREO);
        }
    }
    if(hasStereoPair && isRvc4 && device->isGpuStereoSupported()) {
        supported.push_back(Depth::Algorithm::GPU_STEREO);
    }
    if(hasTof) {
        supported.push_back(Depth::Algorithm::TOF);
    }
    if(isRvc4 && hasStereoPair && hasTof && hasFusionModels) {
        supported.push_back(Depth::Algorithm::TOF_STEREO_FUSION);
    }

    return supported;
}

}  // namespace

Depth::Depth() : DeviceNodeGroup(nullptr) {}

std::shared_ptr<Depth> Depth::build(std::optional<float> fps) {
    requireNotBuilt("Depth::build(fps)");
    stereoOutputFps_ = fps;  // Applied to Camera outputs when a stereo-based backend is wired.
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
    return supportedAlgorithmsFor(device, fetchSupportedModels(device));
}

Depth::Algorithm Depth::getDefaultAlgorithm(const std::shared_ptr<Device>& device) {
    DAI_CHECK_V(device != nullptr, "Depth::getDefaultAlgorithm requires a device.");
    const auto platform = device->getPlatform();
    const bool isRvc4 = platform == Platform::RVC4;
    const auto models = fetchSupportedModels(device);
    const auto supported = supportedAlgorithmsFor(device, models);
    std::optional<std::pair<uint32_t, uint32_t>> resolution;
    if(!supportsAlgorithm(supported, Algorithm::TOF) || (isRvc4 && supportsAlgorithm(supported, Algorithm::STEREO))) {
        resolution = sizeFromDeviceFeatures(device, requireFirstStereoPair(device), isRvc4);
    }
    const auto selected = selectBackend(platform, resolution, DEFAULT_TARGET_FPS, supported, models, false);
    if(isRvc4) validateProcessingResolution(selected.algorithm, resolution);
    return selected.algorithm;
}

bool Depth::exceedsStereoDepthMaxResolution(uint32_t width, uint32_t height) {
    const auto [maxWidth, maxHeight] = maxResolutionForAlgorithm(Algorithm::STEREO);
    return width > maxWidth || height > maxHeight;
}

std::optional<float> Depth::profileFpsLimit(Algorithm algorithm, const Config& config, std::pair<uint32_t, uint32_t> resolution) {
    auto profileConfig = config;
    if(const auto* preset = std::get_if<StereoDepth::PresetMode>(&config)) {
        // setRvc4ProfilePreset gives the aliases the settings of a profiled preset.
        switch(*preset) {
            case StereoDepth::PresetMode::FACE:
            case StereoDepth::PresetMode::HIGH_DETAIL:
            case StereoDepth::PresetMode::ROBOTICS:
            case StereoDepth::PresetMode::ACCURACY:
                profileConfig = StereoDepth::PresetMode::FAST_ACCURACY;
                break;
            case StereoDepth::PresetMode::DEFAULT:
            case StereoDepth::PresetMode::DENSITY:
                profileConfig = StereoDepth::PresetMode::FAST_DENSITY;
                break;
            case StereoDepth::PresetMode::FAST_ACCURACY:
            case StereoDepth::PresetMode::FAST_DENSITY:
                break;
        }
    }
    std::optional<float> limit;
    for(const auto& profile : BACKEND_PROFILES) {
        if(profile.algorithm != algorithm) continue;
        if(!std::holds_alternative<std::monostate>(profileConfig) && profile.config != profileConfig) continue;
        const bool fits = resolution.first <= profile.maxSize.first && resolution.second <= profile.maxSize.second;
        limit = std::max(limit.value_or(0.f), fits ? profile.maxFps : 0.f);
    }
    return limit;
}

void Depth::validateProcessingResolution(Algorithm algorithm, std::optional<std::pair<uint32_t, uint32_t>> resolution) {
    DAI_CHECK_V(resolution || algorithm == Algorithm::NEURAL || algorithm == Algorithm::TOF || algorithm == Algorithm::TOF_STEREO_FUSION,
                "Depth: no valid full resolution configuration found for the stereo cameras; specify a processing size.");
    DAI_CHECK_V(!resolution || (resolution->first > 0 && resolution->second > 0), "Depth: processing width and height must be positive.");
    if(algorithm == Algorithm::STEREO && resolution) {
        validateStereoDepthResolution(resolution->first, resolution->second);
    }
}

Depth::Selection Depth::selectBackend(Platform platform,
                                      std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                      float targetFps,
                                      const std::vector<Algorithm>& supportedAlgorithms,
                                      const std::vector<DeviceModelZoo>& modelFilter,
                                      bool requireFpsAndResolutionMatch,
                                      bool allowAnyNeuralSize) {
    if(supportsAlgorithm(supportedAlgorithms, Algorithm::TOF) && (platform != Platform::RVC4 || !supportsAlgorithm(supportedAlgorithms, Algorithm::STEREO))) {
        return {Algorithm::TOF, std::monostate{}};
    }
    if(platform != Platform::RVC4) {
        return {Algorithm::STEREO, resolveStereoPreset(targetFps, resolution)};
    }

    targetFps = targetFpsWithDefault(targetFps);
    // An explicitly requested FPS is served exactly; the safety margin only applies to inferred FPS.
    const float requiredFps = requireFpsAndResolutionMatch ? targetFps : targetFps * SELECTION_FPS_SAFETY_MARGIN;

    const auto scan = [&](bool anyNeuralSize) {
        return findBackendProfile([&](const BackendProfile& profile) {
            const bool ignoreSize = anyNeuralSize && profile.algorithm == Algorithm::NEURAL;
            return profileMatches(profile, supportedAlgorithms, modelFilter, requiredFps, ignoreSize ? std::nullopt : resolution);
        });
    };
    // Try every backend at the processing size first, so a pinned FPS selects what the same inferred FPS would.
    auto picked = scan(false);
    if(!picked && allowAnyNeuralSize) {
        picked = scan(true);
    }
    if(picked) {
        return {picked->algorithm, picked->config};
    }

    DAI_CHECK_V(!requireFpsAndResolutionMatch,
                "Depth: no available algorithm can serve the requested {} FPS at processing size {}x{}.",
                targetFps,
                resolution.has_value() ? resolution->first : 0,
                resolution.has_value() ? resolution->second : 0);

    if(resolution.has_value()) {
        if(const auto best = pickHighestFpsForResolution(*resolution, supportedAlgorithms, modelFilter)) {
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

    const auto supportedModels = fetchSupportedModels(device);
    const auto supported = supportedAlgorithmsFor(device, supportedModels);

    if(configOverride_) {
        validateExplicitConfig(
            algorithmOverride_, *configOverride_, supported, algorithmOverride_ == Algorithm::NEURAL ? supportedModels : std::vector<DeviceModelZoo>{});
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
                config = resolveStereoPreset(inputs.targetFps, inputs.resolution);
            }
            resolved_ = {chosen, config};
        } else if(resolved_.algorithm == Algorithm::STEREO && sizeOverride_) {
            validateStereoDepthResolution(sizeOverride_->first, sizeOverride_->second);
        }
        return sizeOverride_;
    }

    DAI_CHECK_V(!stereoOutputFps_ || (std::isfinite(*stereoOutputFps_) && *stereoOutputFps_ > 0.f),
                "Depth: requested FPS must be positive and finite (got {}).",
                stereoOutputFps_.value_or(0.f));

    const auto pair = selectStereoPair(device->getStereoPairs(), stereoPairOverride_);
    const auto [left, right] = findCamerasForPair(pipeline, pair, device);
    const auto inputs = gatherWiringInputs(device, pair, left, right, stereoOutputFps_, sizeOverride_);
    const float targetFps = inputs.targetFps;
    const auto& resolution = inputs.resolution;
    const bool fpsPinned = stereoOutputFps_.has_value();
    // Without a requested size, NeuralDepth may use a model whose tensor differs from the camera size.
    const bool allowAnyNeuralSize = fpsPinned && !sizeOverride_;

    if(!configOverride_ && algorithmOverride_ == Algorithm::AUTO) {
        resolved_ = selectBackend(platform, resolution, targetFps, supported, supportedModels, fpsPinned, allowAnyNeuralSize);
    } else if(!configOverride_) {
        resolved_ = {algorithmOverride_, std::monostate{}};
        if(resolved_.algorithm == Algorithm::STEREO && resolution) {
            validateStereoDepthResolution(resolution->first, resolution->second);
        }
        if(resolution
           && (resolved_.algorithm == Algorithm::STEREO || resolved_.algorithm == Algorithm::NEURAL_ASSISTED_STEREO
               || resolved_.algorithm == Algorithm::GPU_STEREO)) {
            const auto [maxW, maxH] = maxResolutionForAlgorithm(resolved_.algorithm);
            DAI_CHECK_V(anyProfileFits(resolved_.algorithm, *resolution),
                        "Depth: resolution exceeds the maximum supported by the requested algorithm (largest profile: {}x{}).",
                        maxW,
                        maxH);
        }

        switch(resolved_.algorithm) {
            case Algorithm::NEURAL: {
                const float requiredFps = fpsPinned ? targetFps : targetFps * SELECTION_FPS_SAFETY_MARGIN;
                auto model = pickNeuralModel(requiredFps, resolution, supportedModels);
                if(!model && allowAnyNeuralSize) {
                    model = pickNeuralModel(requiredFps, std::nullopt, supportedModels);
                }
                DAI_CHECK_V(model || !fpsPinned, "Depth: no supported NeuralDepth model can serve the requested {} FPS.", targetFps);
                resolved_.config = model.value_or(DEFAULT_NEURAL_DEPTH_MODEL);
                break;
            }
            case Algorithm::STEREO:
                resolved_.config = resolveStereoPreset(targetFps, resolution, fpsPinned);
                break;
            case Algorithm::NEURAL_ASSISTED_STEREO:
            case Algorithm::GPU_STEREO:
            case Algorithm::TOF:
            case Algorithm::TOF_STEREO_FUSION:
            case Algorithm::AUTO:
                break;
        }
    }

    auto processingResolution = resolution;
    if(resolved_.algorithm == Algorithm::NEURAL) {
        const auto inputSize = NeuralDepth::getInputSize(neuralModelFromConfig(resolved_.config));
        processingResolution = std::make_pair(static_cast<uint32_t>(inputSize.first), static_cast<uint32_t>(inputSize.second));
    }
    validateProcessingResolution(resolved_.algorithm, processingResolution);
    if(fpsPinned && resolved_.algorithm != Algorithm::TOF_STEREO_FUSION) {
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
    return processingResolution;
}

Depth::StereoWiring Depth::ensureStereoOutputs(Pipeline& pipeline,
                                               const StereoPair& pair,
                                               std::optional<std::pair<uint32_t, uint32_t>> frameSize,
                                               const std::optional<float>& fps) {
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
        lo = left->requestOutput(*outputSize, std::nullopt, ImgResizeMode::CROP, outputFps);
        ro = right->requestOutput(*outputSize, std::nullopt, ImgResizeMode::CROP, outputFps);
        DAI_CHECK_V(lo != nullptr && ro != nullptr, "Camera stereo output request failed.");
    } else {
        lo = left->requestFullResolutionOutput(std::nullopt, outputFps, false);
        ro = right->requestFullResolutionOutput(std::nullopt, outputFps, false);
        DAI_CHECK_V(lo != nullptr && ro != nullptr, "Camera full-resolution stereo output request failed.");
    }

    // A separate preview can be larger than the output requested for Depth.
    const auto resolution = outputSize.value_or(std::make_pair(left->getMaxRequestedWidth(), left->getMaxRequestedHeight()));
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

    if(active == Algorithm::NEURAL) {
        std::optional<Version> osVersion;
        try {
            osVersion = detail::parseDeviceOSVersion(device->getOSVersion());
        } catch(const std::exception& ex) {
            pimpl->logger->debug("Depth: Could not read device OS version: {}", ex.what());
        }
        if(!osVersion || *osVersion < MIN_FAST_NEURAL_OS) {
            pimpl->logger->warn("Depth: NeuralDepth FPS limits were verified on OS {} or newer; OS {} may not reach the requested FPS.",
                                MIN_FAST_NEURAL_OS.toStringSemver(),
                                osVersion ? osVersion->toStringSemver() : std::string("unknown"));
        }
    }

    // Profile limits bound the requested settings; they are not a runtime throughput guarantee.
    if(device->getPlatform() == Platform::RVC4 && stereoOutputFps_ && processingResolution) {
        const auto limit = profileFpsLimit(active, resolved_.config, *processingResolution);
        if(limit && *limit < *stereoOutputFps_) {
            const auto message = fmt::format("Depth: {} config {} cannot serve the requested {} FPS at {}x{}; its profile limit at that size is {} FPS.",
                                             algorithmName(active),
                                             configName(resolved_.config),
                                             *stereoOutputFps_,
                                             processingResolution->first,
                                             processingResolution->second,
                                             *limit);
            // StereoDepth limits are one conservative box for every size, so they only warn until per-size limits are measured.
            if(active != Algorithm::STEREO) throw std::runtime_error(message);
            pimpl->logger->warn("{}", message);
        }
    }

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
            for(const auto& camera : {left, right}) {
                if(camera) {
                    DAI_CHECK_V(camera->properties.fps == CameraProperties::AUTO || camera->properties.fps >= fps,
                                "Depth: TOF_STEREO_FUSION camera {} FPS ({}) must not be below fusion FPS ({}).",
                                camera == left ? "left" : "right",
                                camera->properties.fps,
                                fps);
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
            nasBackend_ = std::make_shared<NeuralAssistedStereo>(device);
            add(nasBackend_);
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, processingResolution, stereoOutputFps_);
            nasBackend_->build(*stereo.left, *stereo.right, DEFAULT_NAS_NEURAL_MODEL, DEFAULT_NAS_RECTIFY);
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
            const auto model = neuralModelFromConfig(resolved_.config);
            const auto is = NeuralDepth::getInputSize(model);
            const std::pair<uint32_t, uint32_t> monoSize{static_cast<uint32_t>(is.first), static_cast<uint32_t>(is.second)};
            neuralBackend_ = std::make_unique<Subnode<NeuralDepth>>(*this, "neuralDepth");
            const auto stereo = ensureStereoOutputs(pipeline, *stereoPair, monoSize, stereoOutputFps_);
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
