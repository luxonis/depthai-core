#include "depthai/pipeline/node/NeuralDepth.hpp"

#include <limits>

#include "pipeline/node/NeuralNetwork.hpp"

namespace dai {
namespace node {

NeuralDepth::Properties& NeuralDepth::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

NeuralDepth::NeuralDepth(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, NeuralDepth, NeuralDepthProperties>(std::move(props)),
      initialConfig(std::make_shared<decltype(properties.initialConfig)>(properties.initialConfig)) {}

std::shared_ptr<NeuralDepth> NeuralDepth::build(Output& leftInput, Output& rightInput, DeviceModelZoo model) {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    leftInput.link(left);
    rightInput.link(right);
#else
    (void)leftInput;
    (void)rightInput;
#endif
    neuralNetwork->setModelFromDeviceZoo(model);
    rectification->setOutputSize(getInputSize(model));
    return std::static_pointer_cast<NeuralDepth>(shared_from_this());
}

std::pair<int, int> NeuralDepth::getInputSize(DeviceModelZoo model) {
    switch(model) {
        case DeviceModelZoo::NEURAL_DEPTH_1248X780:
            return {1248, 780};
        case DeviceModelZoo::NEURAL_DEPTH_1056X660:
            return {1056, 660};
        case DeviceModelZoo::NEURAL_DEPTH_960X600:
            return {960, 600};
        case DeviceModelZoo::NEURAL_DEPTH_864X540:
            return {864, 540};
        case DeviceModelZoo::NEURAL_DEPTH_768X480:
            return {768, 480};
        case DeviceModelZoo::NEURAL_DEPTH_576X360:
            return {576, 360};
        case DeviceModelZoo::NEURAL_DEPTH_480X300:
            return {480, 300};
        case DeviceModelZoo::NEURAL_DEPTH_384X240:
            return {384, 240};
        case DeviceModelZoo::NEURAL_DEPTH_288X180:
            return {288, 180};
        case DeviceModelZoo::NEURAL_DEPTH_192X120:
            return {192, 120};
        case DeviceModelZoo::TOF_NEURAL_FUSION_672X804:
        default:
            throw std::runtime_error("Unknown DeviceModelZoo model");
    }
}

NeuralDepth& NeuralDepth::setRectification(bool enable) {
    rectification->enableRectification(enable);
    return *this;
}

void NeuralDepth::buildInternal() {
    if(device) {
        auto platform = device->getPlatform();
        if(platform != Platform::RVC4) {
            throw std::runtime_error("NeuralDepth node is not supported on RVC2 devices.");
        }

        if(device->isNeuralDepthSupported() == false) {
            throw std::runtime_error("NeuralDepth node is not supported on the connected device - please update LuxonisOS to 1.20.4 or higher.");
        }
    }
    auto defaultModel = DeviceModelZoo::NEURAL_DEPTH_480X300;
    neuralNetwork->setModelFromDeviceZoo(defaultModel);
    rectification->setOutputSize(getInputSize(defaultModel));
    sync->out.link(messageDemux->input);

    for(auto* toGray : {&*leftToGray, &*rightToGray}) {
        toGray->setRunOnHost(false);
        toGray->initialConfig->setFrameType(ImgFrame::Type::GRAY8);
        toGray->setMaxOutputFrameSize(std::numeric_limits<int>::max());  // The default of 1 MiB drops frames above 1280x800
    }
    messageDemux->outputs["left"].link(leftToGray->inputImage);
    messageDemux->outputs["right"].link(rightToGray->inputImage);

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    leftToGray->out.link(rectification->input1);
    rightToGray->out.link(rectification->input2);
#endif

    rectification->output1.link(leftInternal);
    rectification->output2.link(rightInternal);

    rectification->output1.link(neuralNetwork->inputs["left"]);
    rectification->output2.link(neuralNetwork->inputs["right"]);
    neuralNetwork->inputs["left"].setBlocking(true);
    neuralNetwork->inputs["right"].setBlocking(true);

    neuralNetwork->out.link(nnDataInput);
}

void NeuralDepth::buildStage1() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    rectification->sync->setSyncThreshold(sync->getSyncThreshold());
    rectification->sync->setSyncAttempts(sync->getSyncAttempts());
    rectification->sync->setTimestampSource(sync->getTimestampSource());
#endif
}

}  // namespace node
}  // namespace dai
