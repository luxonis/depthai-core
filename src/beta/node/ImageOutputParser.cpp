#include "depthai/beta/node/ImageOutputParser.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "beta/utilities/Classification/ClassificationUtils.hpp"
#include "depthai/common/ModelType.hpp"
#include "depthai/nn_archive/NNArchiveVersionedConfig.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "imgproc/FrameViews.hpp"
#include "imgproc/Tensor.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ErrorMacros.hpp"

namespace dai {
namespace beta {

namespace node {

namespace {

std::shared_ptr<dai::ImgFrame> createImageMessage(const dai::NNData& nnData,
                                                  const std::string& tensorName,
                                                  bool isBGR,
                                                  dai::ImgFrame::Type requestedFrameType) {
    const auto info = nnData.getTensorInfo(tensorName);
    const auto data = nnData.getData();
    std::size_t count = info && !info->dims.empty() ? 1 : 0;
    for(const auto dim : info ? info->dims : std::vector<unsigned>{}) count *= dim;
    utilities::ClassificationUtils::ShapedTensorData tensor;
    dai::span<const float> values;
    if(info && info->dataType == TensorInfo::DataType::FP32 && !info->quantization && info->offset % sizeof(float) == 0
       && reinterpret_cast<std::uintptr_t>(data.data()) % alignof(float) == 0 && info->offset + count * sizeof(float) <= data.size()) {
        values = {reinterpret_cast<const float*>(data.data() + info->offset), count};
        tensor.dims.assign(info->dims.begin(), info->dims.end());
    } else {
        tensor = utilities::ClassificationUtils::getShapedTensorData(nnData, tensorName);
        values = tensor.values;
    }
    auto& dims = tensor.dims;
    if(dims.size() == 4 && dims[0] == 1) {
        dims.erase(dims.begin());
    }
    DAI_CHECK_V(dims.size() == 3, "Expected 3D output tensor, got {}D.", dims.size());
    DAI_CHECK(!values.empty(), "Expected a non-empty output tensor.");

    bool hwc = false;
    if(dims[0] == 1 || dims[0] == 3) {
        hwc = false;
    } else if(dims[2] == 1 || dims[2] == 3) {
        hwc = true;
    } else {
        DAI_CHECK_V(false, "Unexpected image shape. Expected CHW or HWC, got ({}, {}, {}).", dims[0], dims[1], dims[2]);
    }

    const std::size_t height = hwc ? dims[0] : dims[1];
    const std::size_t width = hwc ? dims[1] : dims[2];
    const std::size_t channels = hwc ? dims[2] : dims[0];
    const auto type = channels == 1                                        ? dai::ImgFrame::Type::GRAY8
                      : requestedFrameType == dai::ImgFrame::Type::BGR888p ? dai::ImgFrame::Type::BGR888p
                                                                           : dai::ImgFrame::Type::BGR888i;
    auto frame = std::make_shared<dai::ImgFrame>();
    imgproc::prepareOutput(*frame, type, static_cast<int>(width), static_cast<int>(height));
    const auto out = frame->getData();
    imgproc::tensorToImage(values.data(), values.size(), out.data(), out.size(), static_cast<int>(channels), hwc, type == dai::ImgFrame::Type::BGR888p, !isBGR);
    return frame;
}

}  // namespace

NNArchive ImageOutputParser::createNNArchive(NNModelDescription& modelDesc) {
    if(modelDesc.platform.empty()) {
        auto device = getParentPipeline().getDefaultDevice();
        DAI_CHECK(device != nullptr, "Device is not set. Specify the platform in the NNModelDescription when building without a device.");
        modelDesc.platform = device->getPlatformAsString();
    }
    auto path = getModelFromZoo(modelDesc);
    auto modelType = model::readModelType(path);
    DAI_CHECK(modelType == model::ModelType::NNARCHIVE, "Model from zoo must be an NNArchive to use the build function");
    auto nnArchive = NNArchive(path);
    return nnArchive;
}

NNArchive ImageOutputParser::decodeModel(const Model& model) {
    std::optional<NNArchive> nnArchive;

    if(const auto* s = std::get_if<std::string>(&model)) {
        NNModelDescription description;
        description.model = *s;
        nnArchive = createNNArchive(description);
    } else if(const auto* desc = std::get_if<NNModelDescription>(&model)) {
        NNModelDescription tmpDesc = *desc;
        nnArchive = createNNArchive(tmpDesc);
    } else if(const auto* archive = std::get_if<NNArchive>(&model)) {
        nnArchive = *archive;
    }

    DAI_CHECK_V(nnArchive.has_value(), "Unsupported model type passed to ImageOutputParser::build");
    return *nnArchive;
}

std::shared_ptr<ImageOutputParser> ImageOutputParser::build(Node::Output& nnInput, const Model& model) {
    auto nnArchive = decodeModel(model);
    setConfig(nnArchive.getVersionedConfig());
    nnInput.link(input);
    return std::static_pointer_cast<ImageOutputParser>(shared_from_this());
}

std::shared_ptr<ImageOutputParser> ImageOutputParser::build(Node::Output& nnInput, const dai::nn_archive::v1::Head& head) {
    setConfig(head);
    nnInput.link(input);
    return std::static_pointer_cast<ImageOutputParser>(shared_from_this());
}

void ImageOutputParser::setNNArchive(const NNArchive& nnArchive) {
    setConfig(nnArchive.getVersionedConfig());
}

void ImageOutputParser::setNNArchiveHead(const dai::nn_archive::v1::Head& head) {
    setConfig(head);
}

void ImageOutputParser::setConfig(const dai::NNArchiveVersionedConfig& config) {
    DAI_CHECK_V(config.getVersion() == NNArchiveConfigVersion::V1, "Only NNArchive config V1 is supported.");
    const auto& configV1 = config.getConfig<nn_archive::v1::Config>();
    DAI_CHECK(configV1.model.heads, "Heads array is not defined in the NN Archive config file.");

    int imageOutputHeads = 0;
    auto imageOutputHead = dai::nn_archive::v1::Head{};
    for(const auto& head : *configV1.model.heads) {
        if(head.parser == NAME) {
            imageOutputHeads++;
            imageOutputHead = head;
        }
    }

    DAI_CHECK_V(imageOutputHeads > 0, "NNArchive does not contain an ImageOutputParser head.");
    DAI_CHECK_V(imageOutputHeads == 1, "NNArchive contains {} ImageOutputParser heads. Please build with a specific head.", imageOutputHeads);

    setConfig(imageOutputHead);
}

void ImageOutputParser::setConfig(const dai::nn_archive::v1::Head& head) {
    DAI_CHECK_V(head.parser == NAME, "The provided head is not an ImageOutputParser head, got '{}'.", head.parser);

    const std::size_t numOutputs = head.outputs.has_value() ? head.outputs->size() : 0;
    DAI_CHECK_V(head.outputs.has_value() && numOutputs == 1, "ImageOutputParser expects exactly 1 output layer, got {} layers.", numOutputs);
    setOutputLayerName(head.outputs->front());

    const auto& extraParams = head.metadata.extraParams;

    if(extraParams.is_object() && extraParams.contains("output_is_bgr") && !extraParams.at("output_is_bgr").is_null()) {
        const auto& outputIsBGRJson = extraParams.at("output_is_bgr");
        DAI_CHECK(outputIsBGRJson.is_boolean(), "output_is_bgr must be a boolean.");
        setBGROutput(outputIsBGRJson.get<bool>());
    }
}

void ImageOutputParser::setOutputLayerName(const std::string& outputLayerName) {
    properties.outputLayerName = outputLayerName;
}

std::string ImageOutputParser::getOutputLayerName() const {
    return properties.outputLayerName;
}

void ImageOutputParser::setBGROutput(bool outputIsBGR) {
    properties.outputIsBGR = outputIsBGR;
}

bool ImageOutputParser::getBGROutput() const {
    return properties.outputIsBGR;
}

void ImageOutputParser::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool ImageOutputParser::runOnHost() const {
    return getDevice() == nullptr || runOnHostVar;
}

void ImageOutputParser::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    ImgFrame::Type requestedFrameType = ImgFrame::Type::BGR888i;
    auto device = getParentPipeline().getDefaultDevice();
    if(device != nullptr && device->getPlatformAsString() == "RVC2") {
        requestedFrameType = ImgFrame::Type::BGR888p;
    }

    std::string resolvedOutputLayerName = properties.outputLayerName;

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

        const auto layerNames = nnData->getAllLayerNames();
        if(resolvedOutputLayerName.empty()) {
            DAI_CHECK_V(
                layerNames.size() == 1, "ImageOutputParser: expected 1 output layer, got {} layers. Please provide the output layer name.", layerNames.size());
            resolvedOutputLayerName = layerNames.front();
        }

        auto message = createImageMessage(*nnData, resolvedOutputLayerName, properties.outputIsBGR, requestedFrameType);
        const auto& transformation = nnData->transformation;
        if(transformation.has_value()) {
            message->setTransformation(*transformation);
        }
        message->setBufferMetadataFrom(nnData);

        logger->debug("ImageOutputParser created image message with size {}x{}", message->getWidth(), message->getHeight());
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
