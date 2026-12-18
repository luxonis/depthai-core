#include "depthai/pipeline/node/GPUStereo.hpp"

#include <cstdint>
#include <limits>
#include <stdexcept>

#include "depthai/device/Device.hpp"

namespace dai {
namespace node {

GPUStereo::Properties& GPUStereo::getProperties() {
    properties.initialConfig = *initialConfig;
    return properties;
}

GPUStereo::GPUStereo(std::unique_ptr<Properties> props)
    : DeviceNodeCRTP<DeviceNode, GPUStereo, GPUStereoProperties>(std::move(props)),
      initialConfig(std::make_shared<decltype(properties.initialConfig)>(properties.initialConfig)) {}

std::shared_ptr<GPUStereo> GPUStereo::build(Output& leftInput, Output& rightInput) {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    leftInput.link(left);
    rightInput.link(right);
#else
    (void)leftInput;
    (void)rightInput;
#endif
    return std::static_pointer_cast<GPUStereo>(shared_from_this());
}

GPUStereo& GPUStereo::setRectification(bool enable) {
    rectificationEnabled = enable;
    if(rectification) {
        (*rectification)->enableRectification(enable);
    }
    return *this;
}

void GPUStereo::buildInternal() {
    if(device) {
        auto platform = device->getPlatform();
        if(platform != Platform::RVC4) {
            throw std::runtime_error("GPUStereo node is only supported on RVC4 devices.");
        }
        if(!device->isGpuStereoSupported()) {
            throw std::runtime_error("GPUStereo node requires an RVC4 device with a GPU.");
        }
    }

    sync->setRunOnHost(false);
    messageDemux->setRunOnHost(false);

    sync->out.link(messageDemux->input);

    for(auto* toGray : {&*leftToGray, &*rightToGray}) {
        toGray->setRunOnHost(false);
        toGray->initialConfig->setFrameType(ImgFrame::Type::GRAY8);
        toGray->setMaxOutputFrameSize(std::numeric_limits<int>::max());  // The default of 1 MiB drops frames above 1280x800
    }
    messageDemux->outputs["left"].link(leftToGray->inputImage);
    messageDemux->outputs["right"].link(rightToGray->inputImage);

    if(rectificationEnabled) {
        if(!rectification) rectification = std::make_unique<Subnode<Rectification>>(*this, "rectification");
        (*rectification)->setRunOnHost(false);
        (*rectification)->enableRectification(true);

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
        leftToGray->out.link((*rectification)->input1);
        rightToGray->out.link((*rectification)->input2);
#endif
        (*rectification)->output1.link(leftInternal);
        (*rectification)->output2.link(rightInternal);
    } else {
        leftToGray->out.link(leftInternal);
        rightToGray->out.link(rightInternal);
    }
}

void GPUStereo::buildStage1() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if(!rectification) return;
    auto& innerSync = (*rectification)->sync;
    innerSync->setSyncThreshold(sync->getSyncThreshold());
    innerSync->setSyncAttempts(sync->getSyncAttempts());
    innerSync->setTimestampSource(sync->getTimestampSource());
#endif
}

}  // namespace node
}  // namespace dai
