#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <memory>

#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/datatype/StereoDepthConfig.hpp"
#include "depthai/pipeline/node/ImageManip.hpp"
#include "depthai/pipeline/node/MessageDemux.hpp"
#include "depthai/pipeline/node/Rectification.hpp"
#include "depthai/properties/StereoDepthProperties.hpp"
#include "depthai/utility/CompilerWarnings.hpp"

namespace dai {
namespace node {

/**
 * @brief StereoDepth node. Compute stereo disparity and depth from left-right image pair.
 *
 * The node does not rectify or sync the images itself. It creates and links these subnodes, on RVC2 and on RVC4:
 *   left  -> ImageManip (GRAY8) -> Rectification -> MessageDemux -> stereo matching
 *   right -> ImageManip (GRAY8) ->
 * The Rectification subnode pairs the two frames by timestamp (with its own Sync subnode) and sends the rectified pair on its syncedOutput.
 */
class StereoDepth : public DeviceNodeCRTP<DeviceNode, StereoDepth, StereoDepthProperties> {
   public:
    constexpr static const char* NAME = "StereoDepth";
    // Constructors and the destructor touch the deprecated inputs/outputs, which must not warn
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    StereoDepth() = default;
    ~StereoDepth() override;
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING

    /**
     * Preset modes for stereo depth.
     */
    enum class PresetMode : std::uint32_t {
        /**
         * @deprecated This mode is deprecated and will be removed in a future release.
         * Prefers accuracy over density. More invalid depth values, but less outliers.
         * This mode does not turn on any post-processing and is light on resources.
         */
        FAST_ACCURACY,
        /**
         * @deprecated This mode is deprecated and will be removed in a future release.
         * Prefers density over accuracy. Less invalid depth values, but more outliers.
         * This mode does not turn on any post-processing and is light on resources.
         */
        FAST_DENSITY,

        DEFAULT,
        FACE,
        HIGH_DETAIL,
        ROBOTICS,
        DENSITY,
        ACCURACY
    };
    std::shared_ptr<StereoDepth> build(Node::Output& left, Node::Output& right, PresetMode presetMode = PresetMode::DEFAULT) {
        setDefaultProfilePreset(presetMode);
        left.link(this->left);
        right.link(this->right);
        return std::static_pointer_cast<StereoDepth>(shared_from_this());
    }

    /**
     * Create StereoDepth node. Note that this API is global and if used autocreated cameras can't be reused.
     * @param autoCreateCameras If true, will create left and right nodes if they don't exist
     * @param presetMode Preset mode for stereo depth
     */
    std::shared_ptr<StereoDepth> build(bool autoCreateCameras,
                                       PresetMode presetMode = PresetMode::DEFAULT,
                                       const std::pair<int, int>& size = {640, 400},
                                       std::optional<float> fps = std::nullopt);

   protected:
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    using DeviceNodeCRTP::DeviceNodeCRTP;
    StereoDepth(std::unique_ptr<Properties> props);
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
    Properties& getProperties();

   private:
    void setRvc2ProfilePreset(PresetMode mode);
    void setRvc4ProfilePreset(PresetMode mode);
   public:
    void buildInternal() override;

   public:
    /**
     * @deprecated This alias is deprecated and will be removed in a future release. Use StereoDepthConfig::MedianFilter instead.
     */
    using MedianFilter
        [[deprecated("StereoDepth::MedianFilter is deprecated and will be removed in a future release. Use StereoDepthConfig::MedianFilter instead.")]] =
            dai::StereoDepthConfig::MedianFilter;

    /**
     * Initial config to use for StereoDepth.
     */
    std::shared_ptr<StereoDepthConfig> initialConfig = std::make_shared<StereoDepthConfig>();

    /**
     * Input StereoDepthConfig message with ability to modify parameters in runtime.
     */
    Input inputConfig{
        *this, {"inputConfig", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::StereoDepthConfig, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Input align to message.
     * Default queue is non-blocking with size 1.
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use the ImageAlign node instead.
     */
    [[deprecated("StereoDepth::inputAlignTo is deprecated and will be removed in a future release. Use the ImageAlign node instead.")]] Input inputAlignTo{
        *this, {"inputAlignTo", DEFAULT_GROUP, false, 1, {{DatatypeEnum::ImgFrame, false}}, true}};

    /**
     * Converts the 'left' input to GRAY8 for the Rectification subnode
     */
    Subnode<ImageManip> manipLeft{*this, "manipLeft"};

    /**
     * Converts the 'right' input to GRAY8 for the Rectification subnode
     */
    Subnode<ImageManip> manipRight{*this, "manipRight"};

    /**
     * Pairs the grayscale left and right frames by timestamp and rectifies the pair
     */
    Subnode<Rectification> rectification{*this, "rectification"};

    /**
     * Splits the rectified pair (the syncedOutput of the Rectification subnode) into the internal left and right inputs
     */
    Subnode<MessageDemux> messageDemux{*this, "messageDemux"};

#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    /**
     * Input for left ImgFrame of left-right pair
     */
    Input& left{manipLeft->inputImage};

    /**
     * Input for right ImgFrame of left-right pair
     */
    Input& right{manipRight->inputImage};

    /**
     * Internal input for the rectified left ImgFrame. Linked by the node itself; the device knows it as 'left'.
     */
    Input leftInternal{*this, {"left", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ImgFrame, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Internal input for the rectified right ImgFrame. Linked by the node itself; the device knows it as 'right'.
     */
    Input rightInternal{*this, {"right", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ImgFrame, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};
#else
    // On the device the subnodes are separate nodes, so these are the inputs that 'leftInternal' and 'rightInternal' are on the host
    Input left{*this, {"left", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ImgFrame, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    Input right{*this, {"right", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::ImgFrame, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};
#endif

    /**
     * Outputs ImgFrame message that carries RAW16 encoded (0..65535) depth data in depth units (millimeter by default).
     *
     * Non-determined / invalid depth values are set to 0
     */
    Output depth{*this, {"depth", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW8 / RAW16 encoded disparity data:
     * RAW8 encoded (0..95) for standard mode;
     * RAW8 encoded (0..190) for extended disparity mode;
     * RAW16 encoded for subpixel disparity mode:
     * - 0..760 for 3 fractional bits (by default)
     * - 0..1520 for 4 fractional bits
     * - 0..3040 for 5 fractional bits
     */
    Output disparity{*this, {"disparity", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Passthrough ImgFrame message from 'left' Input.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::syncedLeft is deprecated and will be removed in a future release.")]] Output syncedLeft{
        *this, {"syncedLeft", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Passthrough ImgFrame message from 'right' Input.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::syncedRight is deprecated and will be removed in a future release.")]] Output syncedRight{
        *this, {"syncedRight", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW8 encoded (grayscale) rectified frame data.
     */
    Output rectifiedLeft{*this, {"rectifiedLeft", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW8 encoded (grayscale) rectified frame data.
     */
    Output rectifiedRight{*this, {"rectifiedRight", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs StereoDepthConfig message that contains current stereo configuration.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::outConfig is deprecated and will be removed in a future release.")]] Output outConfig{
        *this, {"outConfig", DEFAULT_GROUP, {{{DatatypeEnum::StereoDepthConfig, false}}}}};

    /**
     * Outputs ImgFrame message that carries left-right check first iteration (before combining with second iteration) disparity map.
     * Useful for debugging/fine tuning.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::debugDispLrCheckIt1 is deprecated and will be removed in a future release.")]] Output debugDispLrCheckIt1{
        *this, {"debugDispLrCheckIt1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries left-right check second iteration (before combining with first iteration) disparity map.
     * Useful for debugging/fine tuning.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::debugDispLrCheckIt2 is deprecated and will be removed in a future release.")]] Output debugDispLrCheckIt2{
        *this, {"debugDispLrCheckIt2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries extended left-right check first iteration (downscaled frame, before combining with second iteration) disparity map.
     * Useful for debugging/fine tuning.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::debugExtDispLrCheckIt1 is deprecated and will be removed in a future release.")]] Output debugExtDispLrCheckIt1{
        *this, {"debugExtDispLrCheckIt1", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries extended left-right check second iteration (downscaled frame, before combining with first iteration) disparity map.
     * Useful for debugging/fine tuning.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::debugExtDispLrCheckIt2 is deprecated and will be removed in a future release.")]] Output debugExtDispLrCheckIt2{
        *this, {"debugExtDispLrCheckIt2", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries cost dump of disparity map.
     * Useful for debugging/fine tuning.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::debugDispCostDump is deprecated and will be removed in a future release.")]] Output debugDispCostDump{
        *this, {"debugDispCostDump", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Outputs ImgFrame message that carries RAW8 confidence map.
     * Lower values mean lower confidence of the calculated disparity value.
     * RGB alignment, left-right check or any postprocessing (e.g., median filter) is not performed on confidence map.
     */
    Output confidenceMap{*this, {"confidenceMap", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Specify local filesystem paths to the mesh calibration files for 'left' and 'right' inputs.
     *
     * When a mesh calibration is set, it overrides the camera intrinsics/extrinsics matrices.
     * Overrides useHomographyRectification behavior.
     * Mesh format: a sequence of (y,x) points as 'float' with coordinates from the input image
     * to be mapped in the output. The mesh can be subsampled, configured by `setMeshStep`.
     *
     * With a 1280x800 resolution and the default (16,16) step, the required mesh size is:
     *
     * width: 1280 / 16 + 1 = 81
     *
     * height: 800 / 16 + 1 = 51
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::loadMeshFiles is deprecated and will be removed in a future release.")]] void loadMeshFiles(
        const std::filesystem::path& pathLeft, const std::filesystem::path& pathRight);

    /**
     * Specify mesh calibration data for 'left' and 'right' inputs, as vectors of bytes.
     * Overrides useHomographyRectification behavior.
     * See `loadMeshFiles` for the expected data format
     *
     * Not supported any more and throws: the Rectification subnode rectifies from the calibration, and StereoDepth has no warp of its own.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::loadMeshData is deprecated and will be removed in a future release.")]] void loadMeshData(
        const std::vector<std::uint8_t>& dataLeft, const std::vector<std::uint8_t>& dataRight);

    /**
     * Set the distance between mesh points. Default: (16, 16)
     *
     * Has no effect: the Rectification subnode pairs and rectifies the frames.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setMeshStep is deprecated and will be removed in a future release.")]] void setMeshStep(int width, int height);

    /**
     * Specify input resolution size
     *
     * Optional if MonoCamera exists, otherwise necessary
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setInputResolution is deprecated and will be removed in a future release.")]] void setInputResolution(int width, int height);

    /**
     * Specify input resolution size
     *
     * Optional if MonoCamera exists, otherwise necessary
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setInputResolution is deprecated and will be removed in a future release.")]] void setInputResolution(
        const std::tuple<int, int>& resolution);

    /**
     * Specify disparity/depth output resolution size, implemented by scaling.
     *
     * Currently only applicable when aligning to RGB camera
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setOutputSize is deprecated and will be removed in a future release.")]] void setOutputSize(int width, int height);

    /**
     * Specifies whether the frames resized by `setOutputSize` should preserve aspect ratio,
     * with potential cropping when enabled. Default `true`
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setOutputKeepAspectRatio is deprecated and will be removed in a future release.")]] void setOutputKeepAspectRatio(bool keep);

    /**
     * @param align Set the disparity/depth alignment: centered (between the 'left' and 'right' inputs),
     * or from the perspective of a rectified output stream
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use the ImageAlign node instead.
     */
    [[deprecated("StereoDepth::setDepthAlign is deprecated and will be removed in a future release. Use the ImageAlign node instead.")]] void setDepthAlign(
        Properties::DepthAlign align);

    /**
     * Align disparity/depth to the perspective of the given camera socket.
     *
     * Sets StereoDepthProperties::depthAlignCamera. When not AUTO, it takes precedence over the
     * StereoDepthConfig DepthAlign mode (set with the other setDepthAlign overload or initialConfig).
     * Whether the output matches the raw or the rectified view of that camera is decided by the
     * device firmware and is not set here. To choose explicitly between the rectified and the raw
     * view of the left or right input, use setDepthAlign(Properties::DepthAlign) with RECTIFIED_LEFT /
     * RECTIFIED_RIGHT or LEFT / RIGHT instead. The RVC4 firmware does not read this setting.
     *
     * @param camera Camera from whose perspective the disparity/depth will be aligned
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use the ImageAlign node instead.
     */
    [[deprecated("StereoDepth::setDepthAlign is deprecated and will be removed in a future release. Use the ImageAlign node instead.")]] void setDepthAlign(
        CameraBoardSocket camera);

    /**
     * Rectify input images or not. Turns the Rectification subnode on or off.
     *
     * @deprecated This function is deprecated and will be removed in a future release. The rectification state is now automatically detected from
     * the image transformations of the input frames: frames that are already rectified are forwarded unchanged.
     */
    [[deprecated("StereoDepth::setRectification is deprecated and will be removed in a future release. The rectification state is now automatically "
                 "detected from the image transformations of the input frames.")]]
    void setRectification(bool enable);

    /**
     * Computes and combines disparities in both L-R and R-L directions, and combine them.
     *
     * For better occlusion handling, discarding invalid disparity values
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use initialConfig->setLeftRightCheck() instead.
     */
    [[deprecated("StereoDepth::setLeftRightCheck is deprecated and will be removed in a future release. Use initialConfig->setLeftRightCheck() instead.")]] void
    setLeftRightCheck(bool enable);

    /**
     * Computes disparity with sub-pixel interpolation (by default 3 fractional bits on RVC2, 4 on RVC4).
     * On RVC2, set the number of fractional bits with setSubpixelFractionalBits.
     *
     * Suitable for long range.
     * On RVC4, subpixel is always enabled with 4 fractional bits.
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use initialConfig->setSubpixel() instead.
     */
    [[deprecated("StereoDepth::setSubpixel is deprecated and will be removed in a future release. Use initialConfig->setSubpixel() instead.")]] void
    setSubpixel(bool enable);

    /**
     * Number of fractional bits for subpixel mode.
     * Default value: 5. On RVC2, the DEFAULT and ROBOTICS presets set 3
     * (StereoDepth::build() uses the DEFAULT preset by default).
     * Valid values: 3,4,5.
     * Defines the number of fractional disparities: 2^x.
     * Median filter postprocessing is supported only for 3 fractional bits.
     *
     * @deprecated This API is deprecated and will be removed in a future release. Use initialConfig->setSubpixelFractionalBits() instead.
     */
    [[deprecated(
        "StereoDepth::setSubpixelFractionalBits is deprecated and will be removed in a future release. Use initialConfig->setSubpixelFractionalBits() "
        "instead.")]] void
    setSubpixelFractionalBits(int subpixelFractionalBits);

    /**
     * Doubles the disparity range, combined from full resolution and downscaled images.
     * The range increases from 0-95 to 0-190 pixels on RVC2 (default disparity search) and from 0-63 to 0-126 pixels on RVC4.
     *
     * Suitable for short range objects.
     */
    void setExtendedDisparity(bool enable);

    /**
     * Fill color for missing data at frame edges
     * @param color Grayscale 0..255, or -1 to replicate pixels
     *
     * Has no effect: the Rectification subnode pairs and rectifies the frames.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setRectifyEdgeFillColor is deprecated and will be removed in a future release.")]] void setRectifyEdgeFillColor(int color);

    /**
     * Enable runtime stereo mode switch, e.g. from standard to LR-check.
     * Note: when enabled resources allocated for worst case to enable switching to any mode.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setRuntimeModeSwitch is deprecated and will be removed in a future release.")]] void setRuntimeModeSwitch(bool enable);

    /**
     * Specify number of frames in pool.
     * @param numFramesPool How many frames should the pool have
     */
    void setNumFramesPool(int numFramesPool);

    /**
     * Specify allocated hardware resources for stereo depth.
     * Suitable only to increase post processing runtime.
     * @param numShaves Number of shaves.
     * @param numMemorySlices Number of memory slices.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setPostProcessingHardwareResources is deprecated and will be removed in a future release.")]] void
    setPostProcessingHardwareResources(int numShaves, int numMemorySlices);

    /**
     * Sets a default preset based on specified option.
     * @param mode Stereo depth preset mode
     *
     * @warning If using alpha scaling on RVC4 the DEFAULT, DENSITY, and FAST_DENSITY presets can produce inaccurate depth in black padded regions, as they
     * prioritize coverage.
     */
    void setDefaultProfilePreset(PresetMode mode);

    /**
     * Use 3x3 homography matrix for stereo rectification instead of sparse mesh generated on device.
     * Default behaviour is AUTO, for lenses with FOV over 85 degrees sparse mesh is used, otherwise 3x3 homography.
     * If custom mesh data is provided through loadMeshData or loadMeshFiles this option is ignored.
     * @param useHomographyRectification true: 3x3 homography matrix generated from calibration data is used for stereo rectification, can't correct lens
     * distortion.
     * false: sparse mesh is generated on-device from calibration data with mesh step specified with setMeshStep (Default: (16, 16)), can correct lens
     * distortion. Implementation for generating the mesh is same as opencv's initUndistortRectifyMap function. Only the first 8 distortion coefficients are
     * used from calibration data.
     *
     * Has no effect: the Rectification subnode pairs and rectifies the frames.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::useHomographyRectification is deprecated and will be removed in a future release.")]] void useHomographyRectification(
        bool useHomographyRectification);

    /**
     * Equivalent to useHomographyRectification(!enableDistortionCorrection)
     *
     * Has no effect: the Rectification subnode pairs and rectifies the frames.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::enableDistortionCorrection is deprecated and will be removed in a future release.")]] void enableDistortionCorrection(
        bool enableDistortionCorrection);

    /**
     * Whether to enable frame syncing inside stereo node or not. Suitable if inputs are known to be synced.
     *
     * Has no effect: the Rectification subnode pairs and rectifies the frames.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setFrameSync is deprecated and will be removed in a future release.")]] void setFrameSync(bool enableFrameSync);

    /**
     * Override baseline from calibration.
     * Used only in disparity to depth conversion.
     * Units are centimeters.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setBaseline is deprecated and will be removed in a future release.")]] void setBaseline(float baseline);

    /**
     * Override focal length from calibration.
     * Used only in disparity to depth conversion.
     * Units are pixels.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setFocalLength is deprecated and will be removed in a future release.")]] void setFocalLength(float focalLength);

    /**
     * Use baseline information for disparity to depth conversion from specs (design data) or from calibration.
     * Default: true
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setDisparityToDepthUseSpecTranslation is deprecated and will be removed in a future release.")]] void
    setDisparityToDepthUseSpecTranslation(bool specTranslation);

    /**
     * Obtain rectification matrices using spec translation (design data) or from calibration in calculations.
     * Should be used only for debugging.
     * Default: false
     *
     * Does not affect rectification any more (the Rectification subnode rectifies). RVC2 still reads it for the deprecated depth alignment.
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setRectificationUseSpecTranslation is deprecated and will be removed in a future release.")]] void
    setRectificationUseSpecTranslation(bool specTranslation);

    /**
     * Use baseline information for depth alignment from specs (design data) or from calibration.
     * Default: true
     *
     * @deprecated This API is deprecated and will be removed in a future release.
     */
    [[deprecated("StereoDepth::setDepthAlignmentUseSpecTranslation is deprecated and will be removed in a future release.")]] void
    setDepthAlignmentUseSpecTranslation(bool specTranslation);

    /**
     * Free scaling parameter between 0 (when all the pixels in the undistorted image are valid)
     * and 1 (when all the source image pixels are retained in the undistorted image).
     * On some high distortion lenses, and/or due to rectification (image rotated) invalid areas may appear even with alpha=0,
     * in these cases alpha < 0.0 helps removing invalid areas.
     * See getOptimalNewCameraMatrix from opencv for more details.
     *
     * Applied by the Rectification subnode; see Rectification::setAlphaScaling.
     */
    void setAlphaScaling(float alpha);
};

}  // namespace node
}  // namespace dai
