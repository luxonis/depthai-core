#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/properties/RectificationProperties.hpp>

#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/node/Sync.hpp"

namespace dai {
namespace node {

class Rectification : public DeviceNodeCRTP<DeviceNode, Rectification, RectificationProperties>, public HostRunnable {
   public:
    constexpr static const char* NAME = "Rectification";
    using DeviceNodeCRTP::DeviceNodeCRTP;

    /**
     * Input images to be rectified
     */
    Input input1{*this, {"input1", DEFAULT_GROUP, true, 4, {{DatatypeEnum::ImgFrame, true}}}};
    Input input2{*this, {"input2", DEFAULT_GROUP, true, 4, {{DatatypeEnum::ImgFrame, true}}}};

    /**
     * Passthrough for input messages (so the node can be placed between other nodes)
     */
    Output passthrough1{*this, {"passthrough1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, true}}}}};
    Output passthrough2{*this, {"passthrough2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, true}}}}};

    /**
     * Send outputs
     */
    Output output1{*this, {"output1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    Output output2{*this, {"output2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Specify whether to run on host or device
     * By default, the node will run on device.
     */
    void setRunOnHost(bool runOnHost);

    /**
     * Set output size
     */
    Rectification& setOutputSize(uint32_t width, uint32_t height);

    /**
     * Set output size
     */
    Rectification& setOutputSize(std::pair<uint32_t, uint32_t> size) {
        return setOutputSize(size.first, size.second);
    }

    /**
     * Enable or disable rectification (useful for minimal changes during debugging)
     */
    Rectification& enableRectification(bool enable) {
        properties.enableRectification = enable;
        return *this;
    }
    /**
     * Lens model for rectification: OPENCV (the default) or BSPLINE, which adds the B-spline correction of each input
     * camera in the calibration of the pipeline or device to the OpenCV model. The rotations and the rectified camera
     * come from the input frames as with OPENCV. The inputs can be scaled or cropped images. Use OPENCV for inputs from
     * a Camera output with enableBsplineCorrection: they are already corrected, and BSPLINE would correct them twice.
     */
    Rectification& setRectificationModel(RectificationModel model) {
        properties.rectificationModel = model;
        return *this;
    }

    /**
     * Check if the node is set to run on host
     */
    bool runOnHost() const override;

    void run() override;

   private:
    bool runOnHostVar = false;
};

}  // namespace node
}  // namespace dai
