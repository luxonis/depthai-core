#pragma once

#include <cstdint>
#include <depthai/capabilities/Capability.hpp>
#include <depthai/capabilities/CapabilityRange.hpp>
#include <depthai/common/optional.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/utility/Serialization.hpp>
#include <optional>

#include "depthai/utility/spimpl.h"

namespace dai {

enum struct ImgResizeMode {
    /**
     * Keeps aspect ratio.
     * Crops the image to get the correct output aspect ratio.
     * Crops some FOV to match the required FOV, then scale. No potential NN accuracy decrease.
     */
    CROP,
    /**
     * Doesn't keep aspect ratio.
     * Squishes or streches the image to fill the required pixel area.
     * Preserves full FOV, but frames are stretched to match the FOV, which might decrease NN accuracy.
     */
    STRETCH,
    /**
     * Keeps aspect ratio.
     * Envelop the image with a background color to get the corect output aspect ratio.
     * Preserves full FOV by padding/letterboxing, but smaller frame means less features which might decrease NN accuracy.
     */
    LETTERBOX,
};

class ImgFrameCapability : public CapabilityCRTP<Capability, ImgFrameCapability> {
   public:
    constexpr static const char* NAME = "dai/img-frame";

    CapabilityRange<std::pair<uint32_t, uint32_t>> size;
    CapabilityRange<float> fps;
    std::optional<ImgFrame::Type> type;
    ImgResizeMode resizeMode{ImgResizeMode::CROP};
    std::optional<bool> enableUndistortion;
    std::optional<float> alphaScaling;
    bool ispOutput = false;
    /**
     * Apply the camera's B-spline correction (see CalibrationHandler::setBsplineCameraCalibration) to every frame, so
     * the OpenCV model of the calibration describes the output exactly. Without enableUndistortion the output keeps its
     * OpenCV distortion; with it the output is undistorted and corrected. Costs one warp per frame. Experimental, RVC4 only.
     * Rectify such frames with RectificationModel::OPENCV: BSPLINE would correct them twice.
     */
    std::optional<bool> enableBsplineCorrection;
    // TODO(jakgra) add optional CapabilityRange fov / max-min horiz. / vertical crop;

    ~ImgFrameCapability() override;

    DEPTHAI_SERIALIZE_DECL(ImgFrameCapability, size, fps, type, resizeMode, enableUndistortion, alphaScaling, ispOutput, enableBsplineCorrection);

   private:
    class Impl;
    spimpl::impl_ptr<Impl> pimpl;
};

}  // namespace dai
