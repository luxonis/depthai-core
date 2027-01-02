#pragma once

#include <spdlog/logger.h>

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <variant>

#include "depthai/common/ModelType.hpp"
#include "depthai/modelzoo/Zoo.hpp"
#include "depthai/nn_archive/NNArchive.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "depthai/nn_archive/v1/Config.hpp"
#include "depthai/nn_archive/v1/Head.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace beta {
namespace node {
namespace detail {

using ParserModel = std::variant<NNModelDescription, NNArchive, std::string>;

inline NNArchive resolveNNArchive(const Node& node, const ParserModel& model, std::string_view nodeName) {
    if(const auto* archive = std::get_if<NNArchive>(&model)) {
        return *archive;
    }

    std::optional<NNModelDescription> modelDesc;
    if(const auto* s = std::get_if<std::string>(&model)) {
        modelDesc.emplace();
        modelDesc->model = *s;
    } else if(const auto* desc = std::get_if<NNModelDescription>(&model)) {
        modelDesc = *desc;
    }

    DAI_CHECK_V(modelDesc.has_value(), "Unsupported model type passed to {}::build", nodeName);

    if(modelDesc->platform.empty()) {
        auto device = node.getParentPipeline().getDefaultDevice();
        DAI_CHECK(device != nullptr, "Device is not set. Specify the platform in the NNModelDescription when building without a device.");
        modelDesc->platform = device->getPlatformAsString();
    }
    auto path = getModelFromZoo(*modelDesc);
    auto modelType = model::readModelType(path);
    DAI_CHECK(modelType == model::ModelType::NNARCHIVE, "Model from zoo must be an NNArchive to use the build function");
    return NNArchive(path);
}

inline const nn_archive::v1::Head& findSingleHead(const NNArchiveVersionedConfig& config,
                                                  std::string_view parserName,
                                                  std::string_view article,
                                                  std::string_view headLabel = {}) {
    DAI_CHECK_V(config.getVersion() == NNArchiveConfigVersion::V1, "Only NNArchive config V1 is supported.");
    const auto& configV1 = config.getConfig<nn_archive::v1::Config>();
    DAI_CHECK(configV1.model.heads, "Heads array is not defined in the NN Archive config file.");

    std::size_t matchingHeads = 0;
    const nn_archive::v1::Head* matchedHead = nullptr;
    for(const auto& head : *configV1.model.heads) {
        if(head.parser == parserName) {
            matchingHeads++;
            matchedHead = &head;
        }
    }

    const std::string_view label = headLabel.empty() ? parserName : headLabel;
    DAI_CHECK_V(matchedHead != nullptr, "NNArchive does not contain {} {} head.", article, label);
    DAI_CHECK_V(matchingHeads == 1, "NNArchive contains {} {} heads. Please build with a specific head.", matchingHeads, label);
    return *matchedHead;
}

template <typename ConfigT>
inline void updateRuntimeConfig(Node::Input& inputConfig, bool inputConfigSync, ConfigT& config, spdlog::logger& logger, std::string_view parserName) {
    std::shared_ptr<ConfigT> candidate;
    if(inputConfigSync) {
        candidate = inputConfig.get<ConfigT>();
    } else {
        auto candidates = inputConfig.tryGetAll<ConfigT>();
        if(!candidates.empty()) {
            candidate = candidates.back();
        }
    }
    if(candidate) {
        if(candidate->validate()) {
            config = *candidate;
        } else {
            logger.warn("{} received an invalid configuration; retaining the previous configuration.", parserName);
        }
    }
}

}  // namespace detail
}  // namespace node
}  // namespace beta
}  // namespace dai
