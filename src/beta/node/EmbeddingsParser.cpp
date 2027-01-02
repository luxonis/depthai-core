#include "depthai/beta/node/EmbeddingsParser.hpp"

#include <cstddef>
#include <memory>
#include <optional>
#include <string>

#include "beta/node/ResolveNNArchive.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace beta {

namespace node {

std::shared_ptr<EmbeddingsParser> EmbeddingsParser::build(Node::Output& nnInput, const Model& model) {
    auto nnArchive = detail::resolveNNArchive(*this, model, NAME);
    setConfig(nnArchive.getVersionedConfig());
    nnInput.link(input);
    return std::static_pointer_cast<EmbeddingsParser>(shared_from_this());
}

std::shared_ptr<EmbeddingsParser> EmbeddingsParser::build(Node::Output& nnInput, const dai::nn_archive::v1::Head& head) {
    setConfig(head);
    nnInput.link(input);
    return std::static_pointer_cast<EmbeddingsParser>(shared_from_this());
}

void EmbeddingsParser::setNNArchive(const NNArchive& nnArchive) {
    setConfig(nnArchive.getVersionedConfig());
}

void EmbeddingsParser::setNNArchiveHead(const dai::nn_archive::v1::Head& head) {
    setConfig(head);
}

void EmbeddingsParser::setConfig(const dai::NNArchiveVersionedConfig& config) {
    setConfig(detail::findSingleHead(config, NAME, "an"));
}

void EmbeddingsParser::setConfig(const dai::nn_archive::v1::Head& head) {
    DAI_CHECK_V(head.parser == NAME, "The provided head is not an EmbeddingsParser head, got '{}'.", head.parser);

    const std::size_t numOutputs = head.outputs.has_value() ? head.outputs->size() : 0;
    DAI_CHECK_V(head.outputs.has_value() && numOutputs == 1, "Embeddings head should have only one output layer, got {} layers.", numOutputs);
    setOutputLayerName(head.outputs->front());
}

void EmbeddingsParser::setOutputLayerName(const std::string& outputLayerName) {
    properties.outputLayerName = outputLayerName;
}

std::string EmbeddingsParser::getOutputLayerName() const {
    return properties.outputLayerName;
}

void EmbeddingsParser::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool EmbeddingsParser::runOnHost() const {
    return getDevice() == nullptr || runOnHostVar;
}

void EmbeddingsParser::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<dai::NNData> nnData;
        {
            auto blockEvent = this->inputBlockEvent();
            nnData = input.get<dai::NNData>();
            if(!nnData) {
                continue;
            }
        }
        auto tGotInput = std::chrono::steady_clock::now();

        if(properties.outputLayerName.empty()) {
            const auto layerNames = nnData->getAllLayerNames();
            DAI_CHECK_V(layerNames.size() == 1,
                        "EmbeddingsParser: Embeddings head should have only one output layer, got {} layers. Please provide the output layer name.",
                        layerNames.size());
        }

        logger->debug("EmbeddingsParser forwarding NNData message");
        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();
            out.send(nnData);
        }
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}

}  // namespace node
}  // namespace beta
}  // namespace dai
