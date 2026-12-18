#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/properties/RectificationProperties.hpp>
#include <optional>

#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/node/Sync.hpp"

namespace dai {
namespace node {

/**
 * @brief Rectification node. Rectifies a pair of images.
 *
 * The node pairs its two inputs by timestamp before it rectifies them. It creates and links these subnodes:
 *   input1 -> Sync -> rectification
 *   input2 ->
 * The rectification reads each pair as one MessageGroup ('input1', 'input2') from the Sync subnode.
 * A frame without a partner within the sync threshold of the Sync subnode (10 ms by default) is dropped.
 */
class Rectification : public DeviceNodeCRTP<DeviceNode, Rectification, RectificationProperties>, public HostRunnable {
   public:
    constexpr static const char* NAME = "Rectification";
    using DeviceNodeCRTP::DeviceNodeCRTP;
    using Backend = RectificationProperties::Backend;

    void buildInternal() override;

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    /**
     * Pairs the two input images by timestamp. Without it, one frame lost on one side would pair every later frame with the wrong partner.
     */
    Subnode<Sync> sync{*this, "sync"};

    /**
     * Input images to be rectified. These are the inputs of the Sync subnode.
     * Only ImgFrame outputs can be linked, and both inputs must be linked. The inputs are blocking with a queue of 4 messages, as they were before
     * the Sync subnode: a full non-blocking queue would drop frames on each side on its own, and so lose pairs.
     */
    Input& input1{sync->inputs["input1"]};
    Input& input2{sync->inputs["input2"]};
#else
    /**
     * Input for the synced pair. On the device the Sync subnode is a separate node, so this is the input that 'inputSyncInternal' is on the host.
     */
    Input inputSync{*this, {"inputSync", DEFAULT_GROUP, true, 4, {{DatatypeEnum::MessageGroup, false}}}};
#endif

    /**
     * Passthrough for input messages (so the node can be placed between other nodes)
     */
    Output passthrough1{*this, {"passthrough1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, true}}}}};
    Output passthrough2{*this, {"passthrough2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, true}}}}};

    /**
     * Rectified outputs. On host and RVC4, color inputs retain their color format, including RGB/BGR channel order and planar layout.
     */
    Output output1{*this, {"output1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    Output output2{*this, {"output2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * The rectified pair in one MessageGroup, with the ImgFrames 'output1' and 'output2' (the same frames that output1 and output2 send).
     * A consumer that needs both frames of a pair should use this output: separate queues can drop one frame of a pair.
     * Each of output1, output2 and syncedOutput is sent only if it is linked.
     */
    Output syncedOutput{*this, {"syncedOutput", DEFAULT_GROUP, {{{DatatypeEnum::MessageGroup, false}}}}};

    /**
     * Specify whether to run on host or device. The Sync subnode runs where the node runs.
     * By default, the node will run on device.
     */
    void setRunOnHost(bool runOnHost);

    /**
     * Set backend preference:
     *  - CPU: OpenCV remapping on the CPU.
     *  - HW: Prefer the hardware warp. On RVC4, pairs that it does not support use the GPU, then the CPU, as in AUTO.
     *  - GPU: Dense OpenCL remapping on the GPU.
     *  - AUTO (default): RVC2 uses the hardware warp of StereoDepth; RVC4 uses the hardware warp (EVA), then the GPU, then the CPU; the host uses the CPU.
     *
     * A backend that is not available falls back to AUTO with a warning: CPU and GPU on RVC2, HW on RVC4 when the
     * hardware warp fails, GPU on RVC4 without a usable GPU or for inputs that it does not support (not 8-bit),
     * and HW and GPU on the host. The requested backend stays in the node's properties.
     *
     * @param backend Backend preference
     * @returns This node for chaining.
     */
    Rectification& setBackend(Backend backend);

    /**
     * Get the backend preference that setBackend() set (default AUTO).
     * A fallback does not change it: the backend that really runs shows only in the log.
     */
    Backend getBackend() const;

    /**
     * Set undistortion scaling for perspective cameras using both rectified image bounds.
     * Applied before output-size scaling. Negative values allow extra cropping.
     * By default no alpha scaling is applied. Ignored when rectification is disabled.
     * Configure before starting the pipeline.
     * @param alpha Finite scaling value: 0 crops to valid pixels in both rotated views; 1 retains their full field of view.
     * Uses the same camera matrix for both outputs. Like cv::getOptimalNewCameraMatrix, fx and fy scale independently and the
     * principal point moves; unlike cv::stereoRectify alpha, fx and fy can differ.
     * @returns This node for chaining.
     */
    Rectification& setAlphaScaling(float alpha);

    /**
     * Get the alpha scaling that setAlphaScaling() set. Empty when no alpha scaling is applied (the default).
     */
    std::optional<float> getAlphaScaling() const;

    /**
     * Set the output size. The node rectifies and resizes in one step. By default each output has the size of its input.
     */
    Rectification& setOutputSize(uint32_t width, uint32_t height);

    /**
     * Set the output size. The node rectifies and resizes in one step. By default each output has the size of its input.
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
     * Check if the node is set to run on host
     */
    bool runOnHost() const override;

    void run() override;

   protected:
    /// Internal implementation hook, not part of the public API: RemapFrame is defined in an internal header.
    struct RemapFrame;

    /// Both outputs must be complete when this method returns.
    virtual void remapPair(const RemapFrame& left, const RemapFrame& right, bool mapsChanged);
    void remapFrame(const RemapFrame& frame);

   private:
    void buildStage1() override;

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    Input inputSyncInternal{*this, { "inputSync", DEFAULT_GROUP, true, 4, { { DatatypeEnum::MessageGroup, false } } }};
#endif

    bool runOnHostVar = false;
};

}  // namespace node
}  // namespace dai
