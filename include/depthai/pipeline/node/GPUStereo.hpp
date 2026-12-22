#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/pipeline/Subnode.hpp>
#include <depthai/pipeline/datatype/GPUStereoConfig.hpp>
#include <depthai/pipeline/node/ImageManip.hpp>
#include <depthai/pipeline/node/Rectification.hpp>
#include <depthai/properties/GPUStereoProperties.hpp>
#include <memory>

namespace dai {
namespace node {

/**
 * @brief GPU-accelerated stereo depth node for RVC4.
 *
 * Computes disparity, depth and a confidence map from a synchronized stereo camera pair with a classical
 * stereo method on the Adreno GPU (OpenCL) and optionally the CPU, see GPUStereoConfig::ComputeMode.
 * Supports both rectified and unrectified inputs (controlled via @ref setRectification). Input sizes:
 * any up to 3840x2160 (4K) in GPU_ONLY mode (default), 1280x800 and 640x400 in GPU_CPU mode.
 */
class GPUStereo : public DeviceNodeCRTP<DeviceNode, GPUStereo, GPUStereoProperties> {
   protected:
    using DeviceNodeCRTP::DeviceNodeCRTP;
    Properties& getProperties() override;
    GPUStereo(std::unique_ptr<Properties> props);

   public:
    constexpr static const char* NAME = "GPUStereo";
    GPUStereo() = default;

    /**
     * @brief Build the node by linking left and right camera outputs.
     */
    std::shared_ptr<GPUStereo> build(Output& left, Output& right);

    /**
     * @brief Enable or disable built-in stereo rectification.
     *
     * When enabled, the node rectifies the input images internally using calibration data.
     * When disabled, inputs are expected to be already rectified.
     */
    GPUStereo& setRectification(bool enable);

   private:
    Subnode<ImageManip> leftToGray{*this, "leftToGray"};
    Subnode<ImageManip> rightToGray{*this, "rightToGray"};

   public:
    /**
     * Pairs the left and right frames by timestamp with its Sync subnode (set the sync threshold on (*rectification)->sync), and rectifies the pair
     * unless setRectification(false) was called. The node always has it.
     */
    std::unique_ptr<Subnode<Rectification>> rectification;

    /**
     * Input for left ImgFrame of left-right pair
     */
    Input& left{leftToGray->inputImage};
    /**
     * Input for right ImgFrame of left-right pair
     */
    Input& right{rightToGray->inputImage};

    /**
     * Internal input for the pair from the Rectification subnode: a MessageGroup with the ImgFrames 'output1' (left) and 'output2' (right)
     */
    Input pairInternal{*this, {"pairInternal", DEFAULT_GROUP, false, 1, {{{DatatypeEnum::MessageGroup, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW16 encoded disparity data.
     */
    Output disparity{*this, {"disparity", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW16 encoded (0..65535) depth data in depth units (millimeter by default).
     *
     * Non-determined / invalid depth values are set to 0
     */
    Output depth{*this, {"depth", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW8 confidence map (0..255).
     * Higher values mean higher confidence of the calculated disparity value; see
     * GPUStereoConfig::confidenceThreshold.
     */
    Output confidenceMap{*this, {"confidenceMap", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    void buildInternal() override;

    /**
     * Initial config to use for GPUStereo.
     *
     * Use this to configure startup parameters before the pipeline starts.
     * Supported: `confidenceThreshold`, `computeMode`, `temporalFilter`, and `maxDisparity`.
     */
    std::shared_ptr<GPUStereoConfig> initialConfig = std::make_shared<GPUStereoConfig>();

   private:
    bool rectificationEnabled = true;
};

}  // namespace node
}  // namespace dai
