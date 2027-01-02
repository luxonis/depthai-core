#include "depthai/pipeline/node/SCRFDParser.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "depthai/device/Device.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/ResolveNNArchive.hpp"
#include "pipeline/utilities/SCRFD/SCRFDUtils.hpp"
#include "pipeline/utilities/TensorReader.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace node {

SCRFDParser::SCRFDParser(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, SCRFDParser, SCRFDParserProperties>(std::move(props)),
      initialConfig(std::make_shared<SCRFDParserConfig>(properties.initialConfig)) {}

SCRFDParser::Properties& SCRFDParser::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

std::shared_ptr<SCRFDParser> SCRFDParser::build(Node::Output& nnInput, const Model& model) {
    auto nnArchive = dai::utilities::resolveNNArchive(*this, model, NAME);
    setConfig(nnArchive.getVersionedConfig());
    nnInput.link(input);
    return std::static_pointer_cast<SCRFDParser>(shared_from_this());
}

std::shared_ptr<SCRFDParser> SCRFDParser::build(Node::Output& nnInput, const dai::nn_archive::v1::Head& head) {
    setConfig(head);
    nnInput.link(input);
    return std::static_pointer_cast<SCRFDParser>(shared_from_this());
}

void SCRFDParser::setNNArchive(const NNArchive& nnArchive) {
    setConfig(nnArchive.getVersionedConfig());
}

void SCRFDParser::setNNArchiveHead(const dai::nn_archive::v1::Head& head) {
    setConfig(head);
}

void SCRFDParser::setConfig(const dai::NNArchiveVersionedConfig& config) {
    setConfig(utilities::findSingleHead(config, NAME, "an"));

    const auto& configV1 = config.getConfig<nn_archive::v1::Config>();
    DAI_CHECK_V(configV1.model.inputs.size() == 1, "Only one input supported for SCRFDParser, got {} inputs.", configV1.model.inputs.size());
    const auto& modelInput = configV1.model.inputs.front();
    const std::string layout = modelInput.layout.value_or("");
    DAI_CHECK_V(layout == "NHWC" || layout == "NCHW", "Input layout {} not supported for input_size extraction.", layout.empty() ? "None" : layout);
    DAI_CHECK_V(modelInput.shape.size() == 4, "Expected a 4D input shape for layout {}, got {} dimensions.", layout, modelInput.shape.size());

    const std::int64_t width = layout == "NHWC" ? modelInput.shape[2] : modelInput.shape[3];
    const std::int64_t height = layout == "NHWC" ? modelInput.shape[1] : modelInput.shape[2];
    DAI_CHECK_V(width > 0 && width <= std::numeric_limits<std::uint32_t>::max() && height > 0 && height <= std::numeric_limits<std::uint32_t>::max(),
                "Invalid input size ({}, {}) declared by the model input.",
                width,
                height);
    setInputSize(static_cast<std::uint32_t>(width), static_cast<std::uint32_t>(height));
}

void SCRFDParser::setConfig(const dai::nn_archive::v1::Head& head) {
    DAI_CHECK_V(head.parser == NAME, "The provided head is not an SCRFDParser head, got '{}'.", head.parser);

    if(head.metadata.confThreshold.has_value()) {
        setConfidenceThreshold(static_cast<float>(*head.metadata.confThreshold));
    }
    if(head.metadata.iouThreshold.has_value()) {
        setIouThreshold(static_cast<float>(*head.metadata.iouThreshold));
    }
    if(head.metadata.maxDet.has_value()) {
        setMaxDetections(static_cast<int>(*head.metadata.maxDet));
    }
    if(head.metadata.classes.has_value()) {
        setLabelNames(*head.metadata.classes);
    }

    const std::vector<std::string> headOutputs = head.outputs.value_or(std::vector<std::string>{});
    std::size_t scoreLayers = 0;
    std::size_t bboxLayers = 0;
    std::size_t kpsLayers = 0;
    for(const auto& layer : headOutputs) {
        scoreLayers += layer.find("score") != std::string::npos ? 1 : 0;
        bboxLayers += layer.find("bbox") != std::string::npos ? 1 : 0;
        kpsLayers += layer.find("kps") != std::string::npos ? 1 : 0;
    }
    DAI_CHECK_V(scoreLayers == bboxLayers && scoreLayers == kpsLayers,
                "Number of score, bbox, and kps layers should be equal, got {}, {}, and {} layers.",
                scoreLayers,
                bboxLayers,
                kpsLayers);
    setOutputLayerNames(headOutputs);

    const auto& extraParams = head.metadata.extraParams;
    if(extraParams.is_object() && extraParams.contains("feat_stride_fpn") && !extraParams.at("feat_stride_fpn").is_null()) {
        const auto& stridesJson = extraParams.at("feat_stride_fpn");
        DAI_CHECK(stridesJson.is_array(), "feat_stride_fpn must be a list.");
        std::vector<std::int64_t> headStrides;
        headStrides.reserve(stridesJson.size());
        for(const auto& strideJson : stridesJson) {
            DAI_CHECK(strideJson.is_number_integer(), "Feature stride must be a list of integers.");
            headStrides.push_back(strideJson.get<std::int64_t>());
        }
        setFeatStrideFPN(headStrides);
    }
    if(extraParams.is_object() && extraParams.contains("num_anchors") && !extraParams.at("num_anchors").is_null()) {
        const auto& numAnchorsJson = extraParams.at("num_anchors");
        DAI_CHECK(numAnchorsJson.is_number_integer(), "Number of anchors must be an integer.");
        setNumAnchors(numAnchorsJson.get<std::int64_t>());
    }
}

void SCRFDParser::setOutputLayerNames(const std::vector<std::string>& outputLayerNames) {
    properties.outputLayerNames = outputLayerNames;
}

std::vector<std::string> SCRFDParser::getOutputLayerNames() const {
    return properties.outputLayerNames;
}

void SCRFDParser::setConfidenceThreshold(float threshold) {
    initialConfig->setConfidenceThreshold(threshold);
}

float SCRFDParser::getConfidenceThreshold() const {
    return initialConfig->getConfidenceThreshold();
}

void SCRFDParser::setIouThreshold(float threshold) {
    initialConfig->setIouThreshold(threshold);
}

float SCRFDParser::getIouThreshold() const {
    return initialConfig->getIouThreshold();
}

void SCRFDParser::setMaxDetections(int maxDetections) {
    initialConfig->setMaxDetections(maxDetections);
}

int SCRFDParser::getMaxDetections() const {
    return initialConfig->getMaxDetections();
}

void SCRFDParser::setInputSize(std::uint32_t width, std::uint32_t height) {
    DAI_CHECK(width > 0 && height > 0, "Input size must be greater than 0.");
    properties.inputSize = std::make_pair(width, height);
}

std::pair<std::uint32_t, std::uint32_t> SCRFDParser::getInputSize() const {
    return properties.inputSize;
}

void SCRFDParser::setFeatStrideFPN(const std::vector<std::int64_t>& featStrideFpn) {
    for(const std::int64_t stride : featStrideFpn) {
        DAI_CHECK_V(stride > 0, "Feature stride must be positive, got {}.", stride);
    }
    properties.featStrideFpn = featStrideFpn;
}

std::vector<std::int64_t> SCRFDParser::getFeatStrideFPN() const {
    return properties.featStrideFpn;
}

void SCRFDParser::setNumAnchors(std::int64_t numAnchors) {
    properties.numAnchors = numAnchors;
}

std::int64_t SCRFDParser::getNumAnchors() const {
    return properties.numAnchors;
}

void SCRFDParser::setLabelNames(const std::vector<std::string>& labelNames) {
    properties.labelNames = labelNames;
}

std::vector<std::string> SCRFDParser::getLabelNames() const {
    return properties.labelNames;
}

void SCRFDParser::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool SCRFDParser::runOnHost() const {
    return getDevice() == nullptr || getDevice()->getPlatform() == Platform::RVC2 || runOnHostVar;
}

void SCRFDParser::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    SCRFDParserConfig activeConfig = *initialConfig;
    DAI_CHECK(activeConfig.validate(), "SCRFDParser initial configuration is invalid.");
    const bool inputConfigSync = inputConfig.getWaitForMessage();

    std::vector<std::string> resolvedOutputLayerNames = properties.outputLayerNames;
    std::vector<utilities::SCRFDUtils::Candidate> candidates;

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<dai::NNData> nnData;
        {
            auto blockEvent = this->inputBlockEvent();
            std::shared_ptr<SCRFDParserConfig> candidate;
            if(inputConfigSync) {
                candidate = inputConfig.get<SCRFDParserConfig>();
            } else {
                auto queued = inputConfig.tryGetAll<SCRFDParserConfig>();
                if(!queued.empty()) {
                    candidate = queued.back();
                }
            }
            if(candidate) {
                if(candidate->validate()) {
                    activeConfig = *candidate;
                } else {
                    logger->warn("SCRFDParser ignored an invalid runtime configuration.");
                }
            }

            nnData = input.get<dai::NNData>();
            if(!nnData) {
                continue;
            }
        }
        auto tGotInput = std::chrono::steady_clock::now();

        if(resolvedOutputLayerNames.empty()) {
            resolvedOutputLayerNames = nnData->getAllLayerNames();
        }
        DAI_CHECK(!properties.featStrideFpn.empty(), "SCRFD decoding requires at least one feature stride.");
        candidates.clear();
        for(const std::int64_t stride : properties.featStrideFpn) {
            const std::string scoreLayerName = "score_" + std::to_string(stride);
            const std::string bboxLayerName = "bbox_" + std::to_string(stride);
            const std::string kpsLayerName = "kps_" + std::to_string(stride);
            for(const auto& layerName : {scoreLayerName, bboxLayerName, kpsLayerName}) {
                DAI_CHECK_V(std::find(resolvedOutputLayerNames.begin(), resolvedOutputLayerNames.end(), layerName) != resolvedOutputLayerNames.end(),
                            "Layer {} not found in the model output.",
                            layerName);
            }

            const utilities::TensorReader scores(*nnData, scoreLayerName);
            const utilities::TensorReader bboxes(*nnData, bboxLayerName);
            const utilities::TensorReader kps(*nnData, kpsLayerName);
            DAI_CHECK_V(bboxes.size() == scores.size() * utilities::SCRFDUtils::BBOX_VALUES_PER_ANCHOR,
                        "SCRFDParser: cannot reshape the {} tensor of size {} into shape ({}, {}).",
                        bboxLayerName,
                        bboxes.size(),
                        scores.size(),
                        utilities::SCRFDUtils::BBOX_VALUES_PER_ANCHOR);
            DAI_CHECK_V(kps.size() == scores.size() * utilities::SCRFDUtils::KPS_VALUES_PER_ANCHOR,
                        "SCRFDParser: cannot reshape the {} tensor of size {} into shape ({}, {}).",
                        kpsLayerName,
                        kps.size(),
                        scores.size(),
                        utilities::SCRFDUtils::KPS_VALUES_PER_ANCHOR);
            DAI_CHECK_V(stride > 0, "Feature stride must be positive, got {}.", stride);
            const std::size_t anchors = utilities::SCRFDUtils::anchorCount(stride, properties);
            DAI_CHECK_V(
                anchors == scores.size(),
                "SCRFD stride {}: got {} scores but {} anchor centers; the tensor size must match the anchor grid derived from the input size ({}, {}), "
                "the stride and the number of anchors.",
                stride,
                scores.size(),
                anchors,
                properties.inputSize.first,
                properties.inputSize.second);
            scores.elements().visit([&](const auto& typedScores) {
                utilities::SCRFDUtils::appendCandidates(typedScores, bboxes, kps, anchors, stride, properties, activeConfig.confidenceThreshold, candidates);
            });
        }

        auto message = std::make_shared<dai::ImgDetections>();
        std::pair<size_t, size_t> frameSize{0, 0};
        const auto& transformation = nnData->transformation;
        if(transformation.has_value()) {
            frameSize = transformation->getSize();
            message->setTransformation(*transformation);
        }
        message->detections = utilities::SCRFDUtils::selectDetections(
            candidates, properties, activeConfig, static_cast<unsigned int>(frameSize.first), static_cast<unsigned int>(frameSize.second));
        message->setBufferMetadataFrom(nnData);

        logger->debug("SCRFDParser created message with {} detections", message->detections.size());
        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            out.send(message);
        }
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}

}  // namespace node
}  // namespace dai
