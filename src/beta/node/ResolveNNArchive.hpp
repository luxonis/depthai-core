#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <variant>

#include "depthai/common/ModelType.hpp"
#include "depthai/modelzoo/Zoo.hpp"
#include "depthai/nn_archive/NNArchive.hpp"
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

}  // namespace detail
}  // namespace node
}  // namespace beta
}  // namespace dai
