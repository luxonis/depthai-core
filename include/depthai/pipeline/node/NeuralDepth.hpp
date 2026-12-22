#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/pipeline/Subnode.hpp>
#include <depthai/pipeline/datatype/NeuralDepthConfig.hpp>
#include <depthai/pipeline/node/ImageManip.hpp>
#include <depthai/pipeline/node/NeuralNetwork.hpp>
#include <depthai/pipeline/node/Rectification.hpp>
#include <depthai/properties/NeuralDepthProperties.hpp>
namespace dai {
namespace node {

/**
 * @brief NeuralDepth node. Compute depth from left-right image pair using neural network.
 */
class NeuralDepth : public DeviceNodeCRTP<DeviceNode, NeuralDepth, NeuralDepthProperties> {
   protected:
    using DeviceNodeCRTP::DeviceNodeCRTP;
    Properties& getProperties() override;
    NeuralDepth(std::unique_ptr<Properties> props);

   public:
    constexpr static const char* NAME = "NeuralDepth";
    NeuralDepth() = default;

    /**
     * Get input size for specific model
     */
    static std::pair<int, int> getInputSize(DeviceModelZoo model);

    /**
     * Enable or disable rectification (useful for prerectified inputs)
     */
    NeuralDepth& setRectification(bool enable);

    /**
     * Initial config to use for NeuralDepth.
     */
    std::shared_ptr<NeuralDepthConfig> initialConfig = std::make_shared<NeuralDepthConfig>();
    std::shared_ptr<NeuralDepth> build(Output& left, Output& right, DeviceModelZoo model = DeviceModelZoo::NEURAL_DEPTH_480X300);

   private:
    Subnode<ImageManip> leftToGray{*this, "leftToGray"};
    Subnode<ImageManip> rightToGray{*this, "rightToGray"};

   public:
    /**
     * Rectifies the pair. Its Sync subnode pairs the left and right frames by timestamp: set the sync threshold on rectification->sync.
     */
    Subnode<Rectification> rectification{*this, "rectification"};
    Subnode<NeuralNetwork> neuralNetwork{*this, "neuralNetwork"};

    /**
     * Input for left ImgFrame of left-right pair
     */
    Input& left{leftToGray->inputImage};
    /**
     * Input for right ImgFrame of left-right pair
     */
    Input& right{rightToGray->inputImage};

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    /**
     * Output for rectified left ImgFrame
     */
    Output& rectifiedLeft{rectification->output1};

    /**
     * Output for rectified right ImgFrame
     */
    Output& rectifiedRight{rectification->output2};
#endif

    /**
     * Input config to modify parameters in runtime.
     */
    Input inputConfig{*this, {"inputConfig", DEFAULT_GROUP, true, 5, {{{DatatypeEnum::NeuralDepthConfig, false}}}}};

    /**
     * Input NNData to parse
     */
    Input nnDataInput{*this, {"nnDataInput", DEFAULT_GROUP, true, 5, {{{DatatypeEnum::NNData, false}}}}};

    /**
     * Internal input for the rectified pair: a MessageGroup with the ImgFrames 'output1' (left) and 'output2' (right), used to extract frame info
     */
    Input pairInternal{*this, {"pairInternal", DEFAULT_GROUP, false, 1, {{{DatatypeEnum::MessageGroup, false}}}}};

    /**
     * Output disparity ImgFrame
     */
    Output disparity{*this, {"disparity", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Output depth ImgFrame
     */
    Output depth{*this, {"depth", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Output edge ImgFrame
     */
    Output edge{*this, {"edge", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Output confidence ImgFrame
     */
    Output confidence{*this, {"confidence", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    void buildInternal() override;
};

}  // namespace node
}  // namespace dai
