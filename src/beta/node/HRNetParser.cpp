#include "depthai/beta/node/HRNetParser.hpp"

#include <cstddef>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "beta/node/ResolveNNArchive.hpp"
#include "beta/utilities/Classification/ClassificationUtils.hpp"
#include "beta/utilities/Keypoints/KeypointsUtils.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace beta {

namespace node {

HRNetParser::HRNetParser(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<BetaNode, HRNetParser, HRNetParserProperties>(std::move(props)),
      initialConfig(std::make_shared<decltype(properties.initialConfig)>(properties.initialConfig)) {}

HRNetParser::Properties& HRNetParser::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

std::shared_ptr<HRNetParser> HRNetParser::build(Node::Output& nnInput, const Model& model) {
    auto nnArchive = detail::resolveNNArchive(*this, model, NAME);
    setConfig(nnArchive.getVersionedConfig());
    nnInput.link(input);
    return std::static_pointer_cast<HRNetParser>(shared_from_this());
}

std::shared_ptr<HRNetParser> HRNetParser::build(Node::Output& nnInput, const dai::nn_archive::v1::Head& head) {
    setConfig(head);
    nnInput.link(input);
    return std::static_pointer_cast<HRNetParser>(shared_from_this());
}

void HRNetParser::setNNArchive(const NNArchive& nnArchive) {
    setConfig(nnArchive.getVersionedConfig());
}

void HRNetParser::setNNArchiveHead(const dai::nn_archive::v1::Head& head) {
    setConfig(head);
}

void HRNetParser::setConfig(const dai::NNArchiveVersionedConfig& config) {
    DAI_CHECK_V(config.getVersion() == NNArchiveConfigVersion::V1, "Only NNArchive config V1 is supported.");
    const auto& configV1 = config.getConfig<nn_archive::v1::Config>();
    DAI_CHECK(configV1.model.heads, "Heads array is not defined in the NN Archive config file.");

    int hrnetHeads = 0;
    auto hrnetHead = dai::nn_archive::v1::Head{};
    for(const auto& head : *configV1.model.heads) {
        if(head.parser == NAME) {
            hrnetHeads++;
            hrnetHead = head;
        }
    }

    DAI_CHECK_V(hrnetHeads > 0, "NNArchive does not contain an HRNetParser head.");
    DAI_CHECK_V(hrnetHeads == 1, "NNArchive contains {} HRNetParser heads. Please build with a specific head.", hrnetHeads);

    setConfig(hrnetHead);
}

void HRNetParser::setConfig(const dai::nn_archive::v1::Head& head) {
    DAI_CHECK_V(head.parser == NAME, "The provided head is not an HRNetParser head, got '{}'.", head.parser);

    const std::size_t numOutputs = head.outputs.has_value() ? head.outputs->size() : 0;
    DAI_CHECK_V(head.outputs.has_value() && numOutputs == 1, "Only one output layer supported for HRNetParser, got {} layers.", numOutputs);
    setOutputLayerName(head.outputs->front());

    const auto& extraParams = head.metadata.extraParams;

    if(const auto scoreThreshold = utilities::KeypointsUtils::readFloatParam(extraParams, "score_threshold")) {
        setScoreThreshold(*scoreThreshold);
    }
    if(const auto labelNames = utilities::KeypointsUtils::readKeypointLabelsParam(extraParams)) {
        setLabelNames(*labelNames);
    }
    const auto edges = utilities::KeypointsUtils::readSkeletonEdgesParam(extraParams);
    if(!edges.empty()) {
        setEdges(edges);
    }
}

void HRNetParser::setOutputLayerName(const std::string& outputLayerName) {
    properties.outputLayerName = outputLayerName;
}

std::string HRNetParser::getOutputLayerName() const {
    return properties.outputLayerName;
}

void HRNetParser::setScoreThreshold(float threshold) {
    initialConfig->setScoreThreshold(threshold);
}

float HRNetParser::getScoreThreshold() const {
    return initialConfig->getScoreThreshold();
}

void HRNetParser::setLabelNames(const std::vector<std::string>& labelNames) {
    properties.labelNames = labelNames;
}

std::vector<std::string> HRNetParser::getLabelNames() const {
    return properties.labelNames;
}

void HRNetParser::setEdges(const std::vector<Edge>& edges) {
    properties.edges = edges;
}

std::vector<Edge> HRNetParser::getEdges() const {
    return properties.edges;
}

void HRNetParser::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool HRNetParser::runOnHost() const {
    return getDevice() == nullptr || runOnHostVar;
}

void HRNetParser::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
    auto config = *initialConfig;
    DAI_CHECK(config.validate(), "HRNetParser initial configuration is invalid.");
    const bool inputConfigSync = inputConfig.getWaitForMessage();

    std::string resolvedOutputLayerName = properties.outputLayerName;

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<dai::NNData> nnData;
        {
            auto blockEvent = this->inputBlockEvent();
            std::shared_ptr<HRNetParserConfig> candidate;
            if(inputConfigSync) {
                candidate = inputConfig.get<HRNetParserConfig>();
            } else {
                auto candidates = inputConfig.tryGetAll<HRNetParserConfig>();
                if(!candidates.empty()) {
                    candidate = candidates.back();
                }
            }
            if(candidate) {
                if(candidate->validate()) {
                    config = *candidate;
                } else {
                    logger->warn("HRNetParser received an invalid configuration; retaining the previous configuration.");
                }
            }

            nnData = input.get<dai::NNData>();
            if(!nnData) {
                continue;
            }
        }
        auto tGotInput = std::chrono::steady_clock::now();
        const HRNetParserConfig configSnapshot = config;

        const auto layerNames = nnData->getAllLayerNames();
        if(resolvedOutputLayerName.empty()) {
            DAI_CHECK_V(
                layerNames.size() == 1, "HRNetParser: expected 1 output layer, got {} layers. Please provide the output layer name.", layerNames.size());
            resolvedOutputLayerName = layerNames.front();
        }

        auto heatmaps = utilities::ClassificationUtils::getNchwTensorData(*nnData, resolvedOutputLayerName);

        auto hrnetKeypoints = utilities::KeypointsUtils::computeHrnetKeypoints(heatmaps.values, heatmaps.dims);

        auto message = utilities::KeypointsUtils::createKeypointsMessage(
            hrnetKeypoints.coordinates, std::move(hrnetKeypoints.scores), configSnapshot.scoreThreshold, properties.labelNames, properties.edges);
        const auto& transformation = nnData->transformation;
        if(transformation.has_value()) {
            message->setTransformation(*transformation);
        }
        message->setBufferMetadataFrom(nnData);

        logger->debug("HRNetParser created message with {} keypoints", message->keypointsList.size());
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
