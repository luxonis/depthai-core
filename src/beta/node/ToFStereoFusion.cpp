#include "depthai/beta/node/ToFStereoFusion.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include "utility/Environment.hpp"
#include "utility/Logging.hpp"

namespace dai::beta::node {

namespace {

constexpr std::pair<uint32_t, uint32_t> BINNED_3_FREQUENCY_TOF_RAW_SIZE{672, 3626};  // The aligned ToF is ready when the rectified stereo pair is
constexpr uint8_t TOF_CONFIDENCE_THRESHOLD_DISABLED = 0;

/**
 * Raw frame size of the ToF sensor mode that the environment variable DEPTHAI_TOF_FUSION_SENSOR_MODE names.
 * This is an internal switch, not a public API yet. Unset, it gives the default mode.
 */
std::pair<uint32_t, uint32_t> tofRawSizeFromEnvironment(std::pair<uint32_t, uint32_t> defaultSize) {
    constexpr const char* variable = "DEPTHAI_TOF_FUSION_SENSOR_MODE";
    const auto mode = utility::getEnvAs<std::string>(variable, "");
    if(mode.empty()) return defaultSize;
    std::pair<uint32_t, uint32_t> size;
    if(mode == "FREQUENCY_3") {
        size = {1344, 7244};
    } else if(mode == "FREQUENCY_2") {
        size = {1344, 4832};
    } else if(mode == "FREQUENCY_1") {
        size = {1344, 2420};
    } else if(mode == "FREQUENCY_2_BINNED") {
        size = {672, 2420};
    } else if(mode == "FREQUENCY_3_BINNED") {
        size = BINNED_3_FREQUENCY_TOF_RAW_SIZE;
    } else {
        throw std::invalid_argument(std::string(variable) + " must be FREQUENCY_3, FREQUENCY_2, FREQUENCY_1, FREQUENCY_2_BINNED or FREQUENCY_3_BINNED, got '"
                                    + mode + "'");
    }
    logger::warn("ToFStereoFusion: ToF sensor mode {} ({}x{} raw) from {}", mode, size.first, size.second, variable);
    return size;
}

struct FusionNetwork {
    std::pair<uint32_t, uint32_t> size;
    float maxFps;
};

FusionNetwork fusionNetwork(DeviceModelZoo model) {
    if(model == DeviceModelZoo::TOF_NEURAL_FUSION_1280X800) return {{1280, 800}, 20.0f};
    if(model == DeviceModelZoo::TOF_NEURAL_FUSION_1024X640) return {{1024, 640}, 30.0f};
    throw std::invalid_argument("ToFStereoFusion model must be TOF_NEURAL_FUSION_1280X800 or TOF_NEURAL_FUSION_1024X640");
}

}  // namespace

ToFStereoFusion::ToFStereoFusion(const std::shared_ptr<Device>& device)
    : DeviceNodeCRTP(device), initialConfig(std::make_shared<ToFStereoFusionConfig>(properties.initialConfig)) {
    if(device && device->getPlatform() != Platform::RVC4) {
        throw std::runtime_error("ToFStereoFusion is only supported on RVC4 devices.");
    }
}

ToFStereoFusion::~ToFStereoFusion() = default;

float ToFStereoFusion::getMaxFps(DeviceModelZoo model) {
    return fusionNetwork(model).maxFps;
}

ToFStereoFusion::Properties& ToFStereoFusion::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

void ToFStereoFusion::buildInternal() {
    if(getDevice() && getDevice()->getPlatform() != Platform::RVC4) {
        throw std::runtime_error("ToFStereoFusion is only supported on RVC4 devices.");
    }
    tofSync->setRunOnHost(false);
    tofSync->out.link(align->input);
    align->setRunOnHost(false);
    align->inputAlignTo.setWaitForMessage(false);  // Only its transformation is used
    rectification->output1.link(alignReference);
    alignTarget.link(align->inputAlignTo);  // The view of the rectified left image at the size the network takes the ToF data in

    sync->setRunOnHost(false);
    sync->setSyncThreshold(std::chrono::milliseconds(15));     // Less than half a frame period at 30 FPS: a pair is of the same moment
    rectification->syncedOutput.link(sync->inputs["stereo"]);  // One message for the pair: a pair that Rectification matched cannot be split again
    align->outputAligned.link(sync->inputs["tof"]);
    sync->out.link(syncedInputs);

    nnInput.link(neuralNetwork->input);
    neuralNetwork->out.link(nnDataInput);
    neuralNetwork->setModelFromDeviceZoo(DeviceModelZoo::TOF_NEURAL_FUSION_1280X800);
    neuralNetwork->setNumInferenceThreads(1);  // One network instance keeps the results in order
}

std::shared_ptr<ToFStereoFusion> ToFStereoFusion::build(const std::shared_ptr<dai::node::Camera>& left,
                                                        const std::shared_ptr<dai::node::Camera>& right,
                                                        std::optional<float> requestedFps,
                                                        DeviceModelZoo model) {
    const auto network = fusionNetwork(model);
    const auto networkSize = network.size;
    const float fps = requestedFps.value_or(network.maxFps);
    if(!std::isfinite(fps) || fps <= 0.0f) {
        throw std::invalid_argument("ToFStereoFusion FPS must be finite and positive");
    }
    if(fps > network.maxFps) {
        throw std::invalid_argument(
            fmt::format("ToFStereoFusion FPS must not be above {} for the {}x{} network", network.maxFps, networkSize.first, networkSize.second));
    }
    if(!left || !right) {
        throw std::invalid_argument("ToFStereoFusion requires two camera nodes");
    }

    const auto leftSize = std::make_pair(left->getMaxWidth(), left->getMaxHeight());
    const auto rightSize = std::make_pair(right->getMaxWidth(), right->getMaxHeight());
    if(leftSize != rightSize) {
        throw std::invalid_argument("ToFStereoFusion camera nodes must have matching maximum resolutions");
    }
    const auto leftFps = left->properties.fps;
    const auto rightFps = right->properties.fps;
    if((leftFps != CameraProperties::AUTO && leftFps < fps) || (rightFps != CameraProperties::AUTO && rightFps < fps)) {
        throw std::invalid_argument("ToFStereoFusion camera FPS must not be below fusion FPS");
    }
    if(leftFps != CameraProperties::AUTO && rightFps != CameraProperties::AUTO && leftFps != rightFps) {
        logger::warn("ToFStereoFusion camera FPS values differ (left: {}, right: {}); outputs may not synchronize", leftFps, rightFps);
    }

    properties.networkWidth = networkSize.first;
    properties.networkHeight = networkSize.second;
    neuralNetwork->setModelFromDeviceZoo(model);
    auto* leftOutput = left->requestOutput(networkSize, ImgFrame::Type::GRAY8, ImgResizeMode::STRETCH, fps, false);
    auto* rightOutput = right->requestOutput(networkSize, ImgFrame::Type::GRAY8, ImgResizeMode::STRETCH, fps, false);
    rectification->setBackend(dai::node::Rectification::Backend::HW);
    rectification->setAlphaScaling(0.0f);
    rectification->setOutputSize(networkSize);
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    leftOutput->link(rectification->input1);
    rightOutput->link(rectification->input2);
#endif

    tof->buildWithRawSize(CameraBoardSocket::AUTO, ToFConfig::Profile::MID_RANGE, fps, tofRawSizeFromEnvironment(BINNED_3_FREQUENCY_TOF_RAW_SIZE));
    tof->tofBaseNode.initialConfig->setConfidenceThreshold(TOF_CONFIDENCE_THRESHOLD_DISABLED);
    tof->tofBaseNode.depth.link(tofSync->inputs["depth"]);  // Align takes the depth of a group from the entry "depth"
    tof->tofBaseNode.confidence.link(tofSync->inputs["confidence"]);
    return std::static_pointer_cast<ToFStereoFusion>(shared_from_this());
}

}  // namespace dai::beta::node
