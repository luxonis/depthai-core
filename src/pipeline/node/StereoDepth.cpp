#include "depthai/pipeline/node/StereoDepth.hpp"

#include <fmt/format.h>  // fmt::format
#include <fmt/std.h>     // std::filesystem::path formatting

#include <cmath>
#include <fstream>
#include <limits>

#include "depthai/capabilities/ImgFrameCapability.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/StereoDepthConfig.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace node {

std::shared_ptr<StereoDepth> StereoDepth::build(bool autoCreateCameras, PresetMode presetMode, const std::pair<int, int>& size, std::optional<float> fps) {
    if(!autoCreateCameras) {
        return std::static_pointer_cast<StereoDepth>(shared_from_this());
    }
    // TODO(Morato) - push this further, consider if cameras have already been used etc.
    // First get the default stereo pairs
    auto stereoPairs = device->getAvailableStereoPairs();
    if(stereoPairs.empty()) {
        auto deviceName = device->getDeviceName();
        auto boardName = device->readCalibration().getEepromData().boardName;
        throw std::runtime_error(fmt::format("Device {} ({}) does not have stereo pair available", deviceName, boardName));
    }
    auto stereoPair = stereoPairs[0];
    auto pipeline = getParentPipeline();
    auto left = pipeline.create<dai::node::Camera>(device)->build(stereoPair.left);
    auto right = pipeline.create<dai::node::Camera>(device)->build(stereoPair.right);

    return build(
        *left->requestOutput(size, std::nullopt, ImgResizeMode::CROP, fps), *right->requestOutput(size, std::nullopt, ImgResizeMode::CROP, fps), presetMode);
}

StereoDepth::StereoDepth(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, StereoDepth, StereoDepthProperties>(std::move(props)),
      initialConfig(std::make_shared<decltype(properties.initialConfig)>(properties.initialConfig)) {}

StereoDepth::Properties& StereoDepth::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

void StereoDepth::loadMeshData(const std::vector<std::uint8_t>& dataLeft, const std::vector<std::uint8_t>& dataRight) {
    if(dataLeft.size() != dataRight.size()) {
        throw std::runtime_error("StereoDepth | left and right mesh sizes must match");
    }

    Asset meshAsset;
    std::string assetKey;
    meshAsset.alignment = 64;

    meshAsset.setData(dataLeft);
    assetKey = "meshLeft";
    properties.mesh.meshLeftUri = assetManager.set(assetKey, meshAsset)->getRelativeUri();

    meshAsset.setData(dataRight);
    assetKey = "meshRight";
    properties.mesh.meshRightUri = assetManager.set(assetKey, meshAsset)->getRelativeUri();

    properties.mesh.meshSize = static_cast<uint32_t>(meshAsset.getSize());
}

void StereoDepth::loadMeshFiles(const std::filesystem::path& pathLeft, const std::filesystem::path& pathRight) {
    std::ifstream streamLeft(pathLeft, std::ios::binary);
    if(!streamLeft.is_open()) {
        throw std::runtime_error(fmt::format("StereoDepth | Cannot open mesh at path: {}", pathLeft));
    }
    std::vector<std::uint8_t> dataLeft = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(streamLeft), {});

    std::ifstream streamRight(pathRight, std::ios::binary);
    if(!streamRight.is_open()) {
        throw std::runtime_error(fmt::format("StereoDepth | Cannot open mesh at path: {}", pathRight));
    }
    std::vector<std::uint8_t> dataRight = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(streamRight), {});

    loadMeshData(dataLeft, dataRight);
}

void StereoDepth::setMeshStep(int width, int height) {
    constexpr int maxStep = std::numeric_limits<decltype(properties.mesh.stepWidth)>::max();
    DAI_CHECK_V(width > 0 && height > 0 && width <= maxStep && height <= maxStep,
                "StereoDepth | mesh step must be between 1 and {}, got width {}, height {}",
                maxStep,
                width,
                height);
    properties.mesh.stepWidth = width;
    properties.mesh.stepHeight = height;
}

void StereoDepth::buildStage1() {
    const auto device = getDevice();
    if(!properties.mesh.meshSize || properties.width || !device) return;
    const auto& mesh = properties.mesh;
    DAI_CHECK_V(
        mesh.stepWidth > 0 && mesh.stepHeight > 0, "StereoDepth | mesh step must be positive, got width {}, height {}", mesh.stepWidth, mesh.stepHeight);
    const bool isRvc4 = device->getPlatform() == Platform::RVC4;
    const bool meshIgnored = isRvc4 ? !properties.enableRectification : properties.useHomographyRectification.value_or(false);
    if(meshIgnored) return;

    auto pipeline = getParentPipeline();
    const auto linkedCamera = [&](const Input& input) -> std::pair<std::shared_ptr<Camera>, std::string> {
        for(const auto& connection : pipeline.getConnections()) {
            if(connection.inputId == id && connection.inputName == input.getName() && connection.outputGroup == "dynamicOutputs") {
                return {std::dynamic_pointer_cast<Camera>(pipeline.getNode(connection.outputId)), connection.outputName};
            }
        }
        return {};
    };
    const auto [leftCamera, leftOutput] = linkedCamera(left);
    const auto rightCamera = linkedCamera(right).first;
    if(!leftCamera || !rightCamera) return;
    const auto& size = leftCamera->properties.outputRequests.at(std::stoul(leftOutput)).size.value;
    const auto* frameSize = size ? std::get_if<std::pair<uint32_t, uint32_t>>(&*size) : nullptr;
    if(!frameSize) return;
    const auto [width, height] = *frameSize;

    bool isVertical = false;
    if(isRvc4 && pipeline.isCalibrationDataAvailable(device)) {
        try {
            const auto t = pipeline.getCalibrationData(device).getCameraTranslationVector(leftCamera->getBoardSocket(), rightCamera->getBoardSocket(), true);
            isVertical = std::abs(t[1]) > std::abs(t[0]);  // RVC4 rectifies a vertical pair transposed
        } catch(const std::exception&) {
        }
    }
    const auto expected = isVertical ? mesh.expectedSize(height, width) : mesh.expectedSize(width, height);
    DAI_CHECK_V(*mesh.meshSize == expected,
                "StereoDepth | Mesh size {} does not match the {}x{} input with mesh step {}x{}: expected {} bytes{}. Load a mesh made for this input "
                "size, or call setMeshStep with the step the mesh was made for",
                *mesh.meshSize,
                width,
                height,
                mesh.stepWidth,
                mesh.stepHeight,
                expected,
                isVertical ? " for a vertical stereo pair" : "");
}

void StereoDepth::setInputResolution(int width, int height) {
    properties.width = width;
    properties.height = height;
}
void StereoDepth::setInputResolution(const std::tuple<int, int>& resolution) {
    setInputResolution(std::get<0>(resolution), std::get<1>(resolution));
}
void StereoDepth::setOutputSize(int width, int height) {
    auto device = getDevice();
    if(device) {
        auto platform = device->getPlatform();
        if(platform == Platform::RVC4) {
            throw std::runtime_error("StereoDepth | setOutputSize is not supported on RVC4 platform");
        }
    }
    properties.outWidth = width;
    properties.outHeight = height;
}
void StereoDepth::setOutputKeepAspectRatio(bool keep) {
    properties.outKeepAspectRatio = keep;
}

void StereoDepth::setDepthAlign(Properties::DepthAlign align) {
    initialConfig->setDepthAlign(align);
    properties.depthAlignCamera = CameraBoardSocket::AUTO;  // depthAlignCamera would take precedence otherwise
}
void StereoDepth::setDepthAlign(CameraBoardSocket camera) {
    properties.depthAlignCamera = camera;
}

void StereoDepth::setRectification(bool enable) {
    properties.enableRectification = enable;
}
void StereoDepth::setLeftRightCheck(bool enable) {
    initialConfig->setLeftRightCheck(enable);
    properties.initialConfig = *initialConfig;
}
void StereoDepth::setSubpixel(bool enable) {
    initialConfig->setSubpixel(enable);
    properties.initialConfig = *initialConfig;
}
void StereoDepth::setSubpixelFractionalBits(int subpixelFractionalBits) {
    initialConfig->setSubpixelFractionalBits(subpixelFractionalBits);
    properties.initialConfig = *initialConfig;
}
void StereoDepth::setExtendedDisparity(bool enable) {
    initialConfig->setExtendedDisparity(enable);
    properties.initialConfig = *initialConfig;
}
void StereoDepth::setRectifyEdgeFillColor(int color) {
    properties.rectifyEdgeFillColor = color;
}

void StereoDepth::setRuntimeModeSwitch(bool enable) {
    properties.enableRuntimeStereoModeSwitch = enable;
}

void StereoDepth::setNumFramesPool(int numFramesPool) {
    properties.numFramesPool = numFramesPool;
}

void StereoDepth::setPostProcessingHardwareResources(int numShaves, int numMemorySlices) {
    properties.numPostProcessingShaves = numShaves;
    properties.numPostProcessingMemorySlices = numMemorySlices;
}

void StereoDepth::useHomographyRectification(bool useHomographyRectification) {
    properties.useHomographyRectification = useHomographyRectification;
}

void StereoDepth::enableDistortionCorrection(bool enableDistortionCorrection) {
    useHomographyRectification(!enableDistortionCorrection);
}

void StereoDepth::setBaseline(float baseline) {
    properties.baseline = baseline;
}

void StereoDepth::setFocalLength(float focalLength) {
    properties.focalLength = focalLength;
}

void StereoDepth::setDisparityToDepthUseSpecTranslation(bool specTranslation) {
    properties.disparityToDepthUseSpecTranslation = specTranslation;
}

void StereoDepth::setRectificationUseSpecTranslation(bool specTranslation) {
    properties.rectificationUseSpecTranslation = specTranslation;
}

void StereoDepth::setDepthAlignmentUseSpecTranslation(bool specTranslation) {
    properties.depthAlignmentUseSpecTranslation = specTranslation;
}

void StereoDepth::setAlphaScaling(float alpha) {
    properties.alphaScaling = alpha;
}

void StereoDepth::setDefaultProfilePreset(PresetMode mode) {
    auto device = getDevice();
    DAI_CHECK_V(device, "Device is not set, cannot set default profile preset");

    switch(device->getPlatform()) {
        case Platform::RVC2:
            setRvc2ProfilePreset(mode);
            break;
        case Platform::RVC4:
            setRvc4ProfilePreset(mode);
            break;
        case Platform::RVC3:
        default:
            DAI_CHECK_V(false, "Unsupported platform: {}", device->getPlatformAsString());
            break;
    }
}

void StereoDepth::setRvc2ProfilePreset(PresetMode mode) {
    const StereoDepthConfig defaults;  // For the settings that only some presets change
    initialConfig->setExtendedDisparity(defaults.getExtendedDisparity());
    initialConfig->setSubpixel(defaults.getSubpixel());
    initialConfig->setSubpixelFractionalBits(defaults.getSubpixelFractionalBits());
    initialConfig->setMedianFilter(defaults.getMedianFilter());
    initialConfig->postProcessing.filteringOrder = defaults.postProcessing.filteringOrder;
    initialConfig->postProcessing.decimationFilter = defaults.postProcessing.decimationFilter;
    initialConfig->postProcessing.spatialFilter = defaults.postProcessing.spatialFilter;
    initialConfig->postProcessing.temporalFilter.enable = defaults.postProcessing.temporalFilter.enable;
    initialConfig->postProcessing.temporalFilter.alpha = defaults.postProcessing.temporalFilter.alpha;
    initialConfig->postProcessing.temporalFilter.delta = defaults.postProcessing.temporalFilter.delta;
    initialConfig->postProcessing.speckleFilter = defaults.postProcessing.speckleFilter;
    initialConfig->postProcessing.thresholdFilter = defaults.postProcessing.thresholdFilter;
    initialConfig->postProcessing.holeFilling.highConfidenceThreshold = defaults.postProcessing.holeFilling.highConfidenceThreshold;
    initialConfig->postProcessing.holeFilling.fillConfidenceThreshold = defaults.postProcessing.holeFilling.fillConfidenceThreshold;
    initialConfig->postProcessing.holeFilling.minValidDisparity = defaults.postProcessing.holeFilling.minValidDisparity;
    initialConfig->costAggregation.p2Config.defaultValue = defaults.costAggregation.p2Config.defaultValue;
    initialConfig->costAggregation.p2Config.edgeValue = defaults.costAggregation.p2Config.edgeValue;
    initialConfig->costAggregation.p2Config.smoothValue = defaults.costAggregation.p2Config.smoothValue;
    properties.numPostProcessingShaves = Properties::AUTO;
    properties.numPostProcessingMemorySlices = Properties::AUTO;

    switch(mode) {
        case PresetMode::ACCURACY:
        case PresetMode::FAST_ACCURACY: {
            initialConfig->setConfidenceThreshold(55);
            initialConfig->setLeftRightCheck(true);
            initialConfig->setLeftRightCheckThreshold(5);

            initialConfig->postProcessing.holeFilling.enable = true;
            initialConfig->postProcessing.adaptiveMedianFilter.enable = true;

            initialConfig->confidenceMetrics.occlusionConfidenceWeight = 20;
            initialConfig->confidenceMetrics.motionVectorConfidenceWeight = 4;
            initialConfig->confidenceMetrics.flatnessConfidenceWeight = 4;
            initialConfig->confidenceMetrics.flatnessConfidenceThreshold = 2;

            initialConfig->costAggregation.p1Config.defaultValue = 11;
            initialConfig->costAggregation.p1Config.edgeValue = 10;
            initialConfig->costAggregation.p1Config.smoothValue = 22;
        } break;

        case PresetMode::DENSITY:
        case PresetMode::FAST_DENSITY: {
            initialConfig->setConfidenceThreshold(15);
            initialConfig->setLeftRightCheck(true);
            initialConfig->setLeftRightCheckThreshold(10);

            initialConfig->postProcessing.holeFilling.enable = true;
            initialConfig->postProcessing.holeFilling.highConfidenceThreshold = 100;
            initialConfig->postProcessing.holeFilling.fillConfidenceThreshold = 210;
            initialConfig->postProcessing.holeFilling.minValidDisparity = 3;

            initialConfig->postProcessing.adaptiveMedianFilter.enable = true;

            initialConfig->confidenceMetrics.occlusionConfidenceWeight = 20;
            initialConfig->confidenceMetrics.motionVectorConfidenceWeight = 10;
            initialConfig->confidenceMetrics.flatnessConfidenceWeight = 2;
            initialConfig->confidenceMetrics.flatnessConfidenceThreshold = 5;

            initialConfig->costAggregation.p1Config.defaultValue = 45;
            initialConfig->costAggregation.p1Config.edgeValue = 40;
            initialConfig->costAggregation.p1Config.smoothValue = 49;

            initialConfig->costAggregation.p2Config.defaultValue = 95;
            initialConfig->costAggregation.p2Config.edgeValue = 90;
            initialConfig->costAggregation.p2Config.smoothValue = 99;
        } break;

        case PresetMode::DEFAULT: {
            setRvc2ProfilePreset(PresetMode::DENSITY);  // DEFAULT is DENSITY plus settings that follow
            initialConfig->setLeftRightCheck(true);
            initialConfig->setExtendedDisparity(false);
            initialConfig->setSubpixel(true);
            initialConfig->setSubpixelFractionalBits(3);
            initialConfig->setMedianFilter(MedianFilter::KERNEL_7x7);

            initialConfig->postProcessing.filteringOrder = {StereoDepthConfig::PostProcessing::Filter::DECIMATION,
                                                            StereoDepthConfig::PostProcessing::Filter::MEDIAN,
                                                            StereoDepthConfig::PostProcessing::Filter::SPECKLE,
                                                            StereoDepthConfig::PostProcessing::Filter::SPATIAL,
                                                            StereoDepthConfig::PostProcessing::Filter::TEMPORAL};
            initialConfig->postProcessing.decimationFilter.decimationFactor = 2;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;

            initialConfig->postProcessing.spatialFilter.enable = true;
            initialConfig->postProcessing.spatialFilter.holeFillingRadius = 1;
            initialConfig->postProcessing.spatialFilter.numIterations = 1;
            initialConfig->postProcessing.spatialFilter.alpha = 0.5;
            initialConfig->postProcessing.spatialFilter.delta = 3;

            initialConfig->postProcessing.temporalFilter.enable = true;
            initialConfig->postProcessing.temporalFilter.alpha = 0.5;
            initialConfig->postProcessing.temporalFilter.delta = 3;

            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;
            initialConfig->postProcessing.speckleFilter.differenceThreshold = 2;

            initialConfig->postProcessing.thresholdFilter.minRange = 0;
            initialConfig->postProcessing.thresholdFilter.maxRange = 15000;

            setPostProcessingHardwareResources(3, 3);
        } break;

        case PresetMode::FACE: {
            setRvc2ProfilePreset(PresetMode::DENSITY);  // FACE is DENSITY plus settings that follow
            initialConfig->setLeftRightCheck(true);
            initialConfig->setExtendedDisparity(true);
            initialConfig->setSubpixel(true);
            initialConfig->setSubpixelFractionalBits(5);
            initialConfig->setMedianFilter(MedianFilter::MEDIAN_OFF);

            initialConfig->postProcessing.filteringOrder = {StereoDepthConfig::PostProcessing::Filter::DECIMATION,
                                                            StereoDepthConfig::PostProcessing::Filter::MEDIAN,
                                                            StereoDepthConfig::PostProcessing::Filter::SPECKLE,
                                                            StereoDepthConfig::PostProcessing::Filter::SPATIAL,
                                                            StereoDepthConfig::PostProcessing::Filter::TEMPORAL};
            initialConfig->postProcessing.decimationFilter.decimationFactor = 2;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;

            initialConfig->postProcessing.spatialFilter.enable = true;
            initialConfig->postProcessing.spatialFilter.holeFillingRadius = 1;
            initialConfig->postProcessing.spatialFilter.numIterations = 1;
            initialConfig->postProcessing.spatialFilter.alpha = 0.5;
            initialConfig->postProcessing.spatialFilter.delta = 3;

            initialConfig->postProcessing.temporalFilter.enable = true;
            initialConfig->postProcessing.temporalFilter.alpha = 0.5;
            initialConfig->postProcessing.temporalFilter.delta = 3;

            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;
            initialConfig->postProcessing.speckleFilter.differenceThreshold = 2;

            initialConfig->postProcessing.thresholdFilter.minRange = 30;
            initialConfig->postProcessing.thresholdFilter.maxRange = 3000;

            setPostProcessingHardwareResources(3, 3);
        } break;

        case PresetMode::HIGH_DETAIL: {
            setRvc2ProfilePreset(PresetMode::ACCURACY);  // HIGH_DETAIL is ACCURACY plus settings that follow
            initialConfig->setLeftRightCheck(true);
            initialConfig->setExtendedDisparity(true);
            initialConfig->setSubpixel(true);
            initialConfig->setSubpixelFractionalBits(5);
            initialConfig->setMedianFilter(MedianFilter::MEDIAN_OFF);

            initialConfig->postProcessing.filteringOrder = {StereoDepthConfig::PostProcessing::Filter::DECIMATION,
                                                            StereoDepthConfig::PostProcessing::Filter::MEDIAN,
                                                            StereoDepthConfig::PostProcessing::Filter::SPECKLE,
                                                            StereoDepthConfig::PostProcessing::Filter::SPATIAL,
                                                            StereoDepthConfig::PostProcessing::Filter::TEMPORAL};
            initialConfig->postProcessing.decimationFilter.decimationFactor = 2;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;

            initialConfig->postProcessing.spatialFilter.enable = true;
            initialConfig->postProcessing.spatialFilter.holeFillingRadius = 1;
            initialConfig->postProcessing.spatialFilter.numIterations = 1;
            initialConfig->postProcessing.spatialFilter.alpha = 0.5;
            initialConfig->postProcessing.spatialFilter.delta = 3;

            initialConfig->postProcessing.temporalFilter.enable = true;
            initialConfig->postProcessing.temporalFilter.alpha = 0.5;
            initialConfig->postProcessing.temporalFilter.delta = 3;

            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;
            initialConfig->postProcessing.speckleFilter.differenceThreshold = 2;

            initialConfig->postProcessing.thresholdFilter.minRange = 0;
            initialConfig->postProcessing.thresholdFilter.maxRange = 15000;

            setPostProcessingHardwareResources(3, 3);
        } break;

        case PresetMode::ROBOTICS: {
            setRvc2ProfilePreset(PresetMode::DENSITY);  // ROBOTICS is DENSITY plus settings that follow
            initialConfig->setLeftRightCheck(true);
            initialConfig->setExtendedDisparity(false);
            initialConfig->setSubpixel(true);
            initialConfig->setSubpixelFractionalBits(3);
            initialConfig->setMedianFilter(MedianFilter::KERNEL_7x7);

            initialConfig->postProcessing.filteringOrder = {StereoDepthConfig::PostProcessing::Filter::DECIMATION,
                                                            StereoDepthConfig::PostProcessing::Filter::MEDIAN,
                                                            StereoDepthConfig::PostProcessing::Filter::SPECKLE,
                                                            StereoDepthConfig::PostProcessing::Filter::SPATIAL,
                                                            StereoDepthConfig::PostProcessing::Filter::TEMPORAL};
            initialConfig->postProcessing.decimationFilter.decimationFactor = 2;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;

            initialConfig->postProcessing.spatialFilter.enable = true;
            initialConfig->postProcessing.spatialFilter.holeFillingRadius = 2;
            initialConfig->postProcessing.spatialFilter.numIterations = 1;
            initialConfig->postProcessing.spatialFilter.alpha = 0.5;
            initialConfig->postProcessing.spatialFilter.delta = 20;

            initialConfig->postProcessing.temporalFilter.enable = false;
            initialConfig->postProcessing.temporalFilter.alpha = 0.5;
            initialConfig->postProcessing.temporalFilter.delta = 3;

            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;
            initialConfig->postProcessing.speckleFilter.differenceThreshold = 2;

            initialConfig->postProcessing.thresholdFilter.minRange = 0;
            initialConfig->postProcessing.thresholdFilter.maxRange = 10000;

            setPostProcessingHardwareResources(3, 3);
        } break;

        default:
            DAI_CHECK_V(false, "Unsupported preset mode: {}", static_cast<int>(mode));
            break;
    }
}

void StereoDepth::setRvc4ProfilePreset(PresetMode mode) {
    const StereoDepthConfig defaults;  // For the settings that only some presets change
    initialConfig->setLeftRightCheckThreshold(defaults.getLeftRightCheckThreshold());
    initialConfig->postProcessing.brightnessFilter = defaults.postProcessing.brightnessFilter;
    initialConfig->postProcessing.holeFilling.highConfidenceThreshold = defaults.postProcessing.holeFilling.highConfidenceThreshold;
    initialConfig->postProcessing.holeFilling.fillConfidenceThreshold = defaults.postProcessing.holeFilling.fillConfidenceThreshold;
    initialConfig->postProcessing.holeFilling.minValidDisparity = defaults.postProcessing.holeFilling.minValidDisparity;

    switch(mode) {
        case PresetMode::DENSITY:
        case PresetMode::FAST_DENSITY:
        case PresetMode::DEFAULT: {
            initialConfig->algorithmControl.enableSwLeftRightCheck = true;

            initialConfig->censusTransform.noiseThresholdOffset = 0;
            initialConfig->censusTransform.noiseThresholdScale = -40;

            initialConfig->confidenceMetrics.flatnessConfidenceThreshold = 4;
            initialConfig->confidenceMetrics.flatnessConfidenceWeight = 4;
            initialConfig->confidenceMetrics.motionVectorConfidenceWeight = 0;
            initialConfig->confidenceMetrics.occlusionConfidenceWeight = 28;

            initialConfig->costAggregation.p1Config.defaultValue = 20;
            initialConfig->costAggregation.p1Config.enableAdaptive = false;
            initialConfig->costAggregation.p2Config.defaultValue = 85;
            initialConfig->costAggregation.p2Config.enableAdaptive = false;

            initialConfig->costMatching.enableSwConfidenceThresholding = false;

            initialConfig->postProcessing.adaptiveMedianFilter.enable = true;
            initialConfig->postProcessing.brightnessFilter.maxBrightness = 256;
            initialConfig->postProcessing.brightnessFilter.minBrightness = -1;
            initialConfig->postProcessing.decimationFilter.decimationFactor = 1;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::PIXEL_SKIPPING;
            initialConfig->postProcessing.holeFilling.enable = false;
            initialConfig->postProcessing.spatialFilter.enable = false;
            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;

            initialConfig->setConfidenceThreshold(20);
            initialConfig->setLeftRightCheckThreshold(4);
            initialConfig->setMedianFilter(MedianFilter::KERNEL_5x5);
            initialConfig->setExtendedDisparity(true);
            initialConfig->setLeftRightCheck(false);
        } break;

        case PresetMode::ACCURACY:
        case PresetMode::FAST_ACCURACY:
        case PresetMode::HIGH_DETAIL:
        case PresetMode::FACE:
        case PresetMode::ROBOTICS: {
            initialConfig->algorithmControl.enableSwLeftRightCheck = false;

            initialConfig->censusTransform.noiseThresholdOffset = 0;
            initialConfig->censusTransform.noiseThresholdScale = 84;

            initialConfig->confidenceMetrics.flatnessConfidenceThreshold = 4;
            initialConfig->confidenceMetrics.flatnessConfidenceWeight = 2;
            initialConfig->confidenceMetrics.motionVectorConfidenceWeight = 16;
            initialConfig->confidenceMetrics.occlusionConfidenceWeight = 14;

            initialConfig->costAggregation.p1Config.defaultValue = 16;
            initialConfig->costAggregation.p1Config.enableAdaptive = false;
            initialConfig->costAggregation.p2Config.defaultValue = 65;
            initialConfig->costAggregation.p2Config.enableAdaptive = false;

            initialConfig->costMatching.enableSwConfidenceThresholding = false;

            initialConfig->postProcessing.adaptiveMedianFilter.enable = true;
            initialConfig->postProcessing.decimationFilter.decimationFactor = 1;
            initialConfig->postProcessing.decimationFilter.decimationMode = StereoDepthConfig::PostProcessing::DecimationFilter::DecimationMode::NON_ZERO_MEAN;
            initialConfig->postProcessing.holeFilling.enable = true;
            initialConfig->postProcessing.holeFilling.fillConfidenceThreshold = 251;
            initialConfig->postProcessing.holeFilling.highConfidenceThreshold = 240;
            initialConfig->postProcessing.holeFilling.minValidDisparity = 1;
            initialConfig->postProcessing.spatialFilter.enable = false;
            initialConfig->postProcessing.speckleFilter.enable = true;
            initialConfig->postProcessing.speckleFilter.speckleRange = 200;

            initialConfig->setConfidenceThreshold(97);
            initialConfig->setMedianFilter(MedianFilter::MEDIAN_OFF);
            initialConfig->setExtendedDisparity(true);
            initialConfig->setLeftRightCheck(true);
        } break;

        default:
            DAI_CHECK_V(false, "Unsupported preset mode: {}", static_cast<int>(mode));
            break;
    }
}

void StereoDepth::setFrameSync(bool enableFrameSync) {
    properties.enableFrameSync = enableFrameSync;
}

}  // namespace node
}  // namespace dai
