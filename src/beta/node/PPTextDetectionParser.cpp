#include "depthai/beta/node/PPTextDetectionParser.hpp"

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "beta/node/ResolveNNArchive.hpp"
#include "beta/utilities/Classification/ClassificationUtils.hpp"
#include "beta/utilities/Detection/DetectionUtils.hpp"
#include "beta/utilities/PPText/PPTextUtils.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace beta {

namespace node {

PPTextDetectionParser::PPTextDetectionParser(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<BetaNode, PPTextDetectionParser, PPTextDetectionParserProperties>(std::move(props)),
      initialConfig(std::make_shared<PPTextDetectionParserConfig>(properties.initialConfig)) {}

PPTextDetectionParser::Properties& PPTextDetectionParser::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

std::shared_ptr<PPTextDetectionParser> PPTextDetectionParser::build(Node::Output& nnInput, const Model& model) {
    auto nnArchive = detail::resolveNNArchive(*this, model, NAME);
    setConfig(nnArchive.getVersionedConfig());
    nnInput.link(input);
    return std::static_pointer_cast<PPTextDetectionParser>(shared_from_this());
}

std::shared_ptr<PPTextDetectionParser> PPTextDetectionParser::build(Node::Output& nnInput, const dai::nn_archive::v1::Head& head) {
    setConfig(head);
    nnInput.link(input);
    return std::static_pointer_cast<PPTextDetectionParser>(shared_from_this());
}

void PPTextDetectionParser::setNNArchive(const NNArchive& nnArchive) {
    setConfig(nnArchive.getVersionedConfig());
}

void PPTextDetectionParser::setNNArchiveHead(const dai::nn_archive::v1::Head& head) {
    setConfig(head);
}

void PPTextDetectionParser::setConfig(const dai::NNArchiveVersionedConfig& config) {
    DAI_CHECK_V(config.getVersion() == NNArchiveConfigVersion::V1, "Only NNArchive config V1 is supported.");
    const auto& configV1 = config.getConfig<nn_archive::v1::Config>();
    DAI_CHECK(configV1.model.heads, "Heads array is not defined in the NN Archive config file.");

    int textDetectionHeads = 0;
    auto textDetectionHead = dai::nn_archive::v1::Head{};
    for(const auto& head : *configV1.model.heads) {
        if(head.parser == NAME) {
            textDetectionHeads++;
            textDetectionHead = head;
        }
    }

    DAI_CHECK_V(textDetectionHeads > 0, "NNArchive does not contain a PPTextDetectionParser head.");
    DAI_CHECK_V(textDetectionHeads == 1, "NNArchive contains {} PPTextDetectionParser heads. Please build with a specific head.", textDetectionHeads);

    setConfig(textDetectionHead);
}

void PPTextDetectionParser::setConfig(const dai::nn_archive::v1::Head& head) {
    DAI_CHECK_V(head.parser == NAME, "The provided head is not a PPTextDetectionParser head, got '{}'.", head.parser);

    if(head.metadata.confThreshold.has_value()) {
        setConfidenceThreshold(static_cast<float>(*head.metadata.confThreshold));
    }
    if(head.metadata.maxDet.has_value()) {
        setMaxDetections(static_cast<int>(*head.metadata.maxDet));
    }

    const auto& extraParams = head.metadata.extraParams;
    if(extraParams.is_object() && extraParams.contains("mask_threshold") && !extraParams.at("mask_threshold").is_null()) {
        const auto& maskThresholdJson = extraParams.at("mask_threshold");
        DAI_CHECK(maskThresholdJson.is_number(), "Mask threshold must be a float.");
        setMaskThreshold(maskThresholdJson.get<float>());
    }
}  // Head output names are not used, as in the source: the layer comes from the runtime NN results

void PPTextDetectionParser::setOutputLayerName(const std::string& outputLayerName) {
    properties.outputLayerName = outputLayerName;
}

std::string PPTextDetectionParser::getOutputLayerName() const {
    return properties.outputLayerName;
}

void PPTextDetectionParser::setConfidenceThreshold(float threshold) {
    initialConfig->setConfidenceThreshold(threshold);
}

float PPTextDetectionParser::getConfidenceThreshold() const {
    return initialConfig->getConfidenceThreshold();
}

void PPTextDetectionParser::setMaskThreshold(float maskThreshold) {
    initialConfig->setMaskThreshold(maskThreshold);
}

float PPTextDetectionParser::getMaskThreshold() const {
    return initialConfig->getMaskThreshold();
}

void PPTextDetectionParser::setMaxDetections(int maxDetections) {
    initialConfig->setMaxDetections(maxDetections);
}

int PPTextDetectionParser::getMaxDetections() const {
    return initialConfig->getMaxDetections();
}

void PPTextDetectionParser::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool PPTextDetectionParser::runOnHost() const {
    return getDevice() == nullptr || runOnHostVar;
}

void PPTextDetectionParser::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    PPTextDetectionParserConfig activeConfig = *initialConfig;
    DAI_CHECK(activeConfig.validate(), "PPTextDetectionParser initial configuration is invalid.");
    const bool inputConfigSync = inputConfig.getWaitForMessage();

    std::string resolvedOutputLayerName = properties.outputLayerName;

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<dai::NNData> nnData;
        {
            auto blockEvent = this->inputBlockEvent();
            std::shared_ptr<PPTextDetectionParserConfig> candidate;
            if(inputConfigSync) {
                candidate = inputConfig.get<PPTextDetectionParserConfig>();
            } else {
                auto candidates = inputConfig.tryGetAll<PPTextDetectionParserConfig>();
                if(!candidates.empty()) {
                    candidate = candidates.back();
                }
            }
            if(candidate) {
                if(candidate->validate()) {
                    activeConfig = *candidate;
                } else {
                    logger->warn("PPTextDetectionParser ignored an invalid runtime configuration.");
                }
            }

            nnData = input.get<dai::NNData>();
            if(!nnData) {
                continue;
            }
        }
        auto tGotInput = std::chrono::steady_clock::now();

        const PPTextDetectionParserConfig config = activeConfig;

        const auto layerNames = nnData->getAllLayerNames();
        if(resolvedOutputLayerName.empty()) {
            DAI_CHECK_V(layerNames.size() == 1, "Expected 1 output layer, got {} layers. Please provide the output_layer_name.", layerNames.size());
            resolvedOutputLayerName = layerNames.front();
        }
        auto predictions = utilities::ClassificationUtils::getNchwTensorData(*nnData, resolvedOutputLayerName);

        const auto detections = utilities::PPTextUtils::parsePaddleDetectionOutputs(
            predictions.values, predictions.dims, config.maskThreshold, config.confidenceThreshold, config.maxDetections);

        auto message = utilities::DetectionUtils::createDetectionMessage(detections.bboxes, detections.scores, detections.angles);
        const auto& transformation = nnData->transformation;
        if(transformation.has_value()) {
            utilities::DetectionUtils::setTransformationAndBounds(*message, *transformation);
        }
        message->setBufferMetadataFrom(nnData);

        logger->debug("PPTextDetectionParser created message with {} detections", message->detections.size());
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
}  // namespace beta
}  // namespace dai
