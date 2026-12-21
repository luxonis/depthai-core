#pragma once

#include <depthai/beta/properties/ToFStereoFusionProperties.hpp>
#include <depthai/pipeline/DeviceNodeGroup.hpp>
#include <depthai/pipeline/Subnode.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/node/Align.hpp>
#include <depthai/pipeline/node/Camera.hpp>
#include <depthai/pipeline/node/NeuralNetwork.hpp>
#include <depthai/pipeline/node/Rectification.hpp>
#include <depthai/pipeline/node/Sync.hpp>
#include <depthai/pipeline/node/ToF.hpp>
#include <optional>

namespace dai::beta::node {

/**
 * @brief Experimental node that fuses ToF depth with a stereo camera pair in one neural network.
 *
 * The node rectifies the stereo pair, aligns the ToF depth and confidence to the rectified left image and runs the fusion network on them.
 * Depth and confidence are images in the view of the rectified left camera, with the size of the fusion network: 1280x800 by default, or 1024x640.
 * Where the ToF sensor has no data, depth comes from stereo only.
 *
 * @note This node is supported on RVC4 devices only. Creating it for an RVC2 device throws an exception.
 */
class ToFStereoFusion : public DeviceNodeCRTP<DeviceNode, ToFStereoFusion, ToFStereoFusionProperties> {
   public:
    using Input = Node::Input;
    using Output = Node::Output;

    /** Node type name used during pipeline serialization. */
    constexpr static const char* NAME = "ToFStereoFusion";

    /** Creates a ToFStereoFusion node for the supplied device. */
    explicit ToFStereoFusion(const std::shared_ptr<Device>& device);
    /** Creates a ToFStereoFusion node from serialized properties. */
    explicit ToFStereoFusion(std::unique_ptr<Properties> props)
        : DeviceNodeCRTP(std::move(props)), initialConfig(std::make_shared<ToFStereoFusionConfig>(properties.initialConfig)) {}
    ~ToFStereoFusion() override;

    /**
     * Creates and initializes a ToFStereoFusion node for the supplied device.
     *
     * @param device Device that owns the node.
     * @return Initialized ToFStereoFusion node.
     */
    [[nodiscard]] static std::shared_ptr<ToFStereoFusion> create(const std::shared_ptr<Device>& device) {
        auto node = std::make_shared<ToFStereoFusion>(device);
        node->buildInternal();
        return node;
    }

    /**
     * Configures fusion from a synchronized left and right camera pair.
     *
     * @note This node is supported on RVC4 devices only.
     * @param left Left camera node.
     * @param right Right camera node.
     * @param fps Frame rate for the stereo camera inputs and ToF subnode. Must be finite, positive and not above getMaxFps(model). Defaults to
     * getMaxFps(model).
     * @param model Fusion network: TOF_NEURAL_FUSION_1280X800 (default) or TOF_NEURAL_FUSION_1024X640, which is faster. The outputs have the size of the
     * network.
     * @return This node.
     */
    std::shared_ptr<ToFStereoFusion> build(const std::shared_ptr<dai::node::Camera>& left,
                                           const std::shared_ptr<dai::node::Camera>& right,
                                           std::optional<float> fps = std::nullopt,
                                           DeviceModelZoo model = DeviceModelZoo::TOF_NEURAL_FUSION_1280X800);

    /**
     * Highest frame rate that build() accepts for a fusion network.
     *
     * @param model Fusion network: TOF_NEURAL_FUSION_1280X800 (20 FPS) or TOF_NEURAL_FUSION_1024X640 (30 FPS).
     * @return Frame rate limit in frames per second.
     */
    static float getMaxFps(DeviceModelZoo model);

    /** Initial confidence threshold. */
    std::shared_ptr<ToFStereoFusionConfig> initialConfig;

   public:
    /** Internal ToF pipeline; its depth output is available for downstream use. */
    Subnode<dai::node::ToF> tof{*this, "tof"};
    /** Internal stereo rectification. output1 is the rectified left image, whose view the fused depth has. */
    Subnode<dai::node::Rectification> rectification{*this, "rectification"};
    /** Internal alignment of the ToF depth and confidence to the rectified left image. */
    Subnode<dai::node::Align> align{*this, "align"};
    /** Internal fusion network. */
    Subnode<dai::node::NeuralNetwork> neuralNetwork{*this, "neuralNetwork"};

   private:
    Subnode<dai::node::Sync> tofSync{*this, "tofSync"};
    Subnode<dai::node::Sync> sync{*this, "sync"};

   public:
    /** Fused RAW16 depth in millimeters, in the rectified left view. */
    Output depth{*this, {"depth", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    /** RAW8 confidence of the fused depth (0 worst, 255 best) before the confidence threshold, with the same transformation as depth. */
    Output confidence{*this, {"confidence", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    /** Unrectified left camera input used when the node runs outside the RVC4 device build. */
    Input& inputLeft{rectification->input1};
    /** Unrectified right camera input used when the node runs outside the RVC4 device build. */
    Input& inputRight{rectification->input2};
#endif

   protected:
    Input syncedInputs{*this, {"syncedInputs", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::MessageGroup, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    /** Rectified left image, whose view scaled to the ToF size of the network goes out on alignTarget. */
    Input alignReference{*this, {"alignReference", DEFAULT_GROUP, false, 1, {{{DatatypeEnum::ImgFrame, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    /** Frame without data that carries the transformation to align the ToF frames to. */
    Output alignTarget{*this, {"alignTarget", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    Input nnDataInput{*this, {"nnDataInput", DEFAULT_GROUP, false, 2, {{{DatatypeEnum::NNData, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    Output nnInput{*this, {"nnInput", DEFAULT_GROUP, {{{DatatypeEnum::NNData, false}}}}};

   private:
    Properties& getProperties() override;
    void buildInternal() override;
};

}  // namespace dai::beta::node
