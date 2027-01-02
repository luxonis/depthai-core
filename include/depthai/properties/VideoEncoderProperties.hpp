#pragma once

#include <depthai/common/optional.hpp>

#include "depthai/properties/Properties.hpp"

namespace dai {

/**
 * Specify properties for VideoEncoder such as profile, bitrate, ...
 */
struct VideoEncoderProperties : PropertiesSerializable<Properties, VideoEncoderProperties> {
    /**
     * Rate control mode specifies if constant or variable bitrate should be used (H264 / H265)
     */
    enum class RateControlMode : int { CBR, VBR };

    /**
     * Encoding profile, H264 (AVC), H265 (HEVC), MJPEG or JPEG_TURBO.
     *
     * JPEG_TURBO uses parallel SIMD CPU JPEG encoding on RVC4 for lower latency than hardware MJPEG:
     * - RVC4 only: on other platforms (e.g. RVC2), pipeline build falls back to lossy MJPEG and getProfile() then returns MJPEG.
     * - NV12 input only (lossy JPEG only; setLossless(true) is ignored).
     * - CPU cost: uses up to 6 CPU worker threads; on OAK 4 at 4000x3000@30, one encoder uses ~3.7 of 6 cores and two concurrent encoders drop to ~21 fps.
     */
    enum class Profile : int { H264_BASELINE, H264_HIGH, H264_MAIN, H265_MAIN, MJPEG, JPEG_TURBO };
    /**
     * Specifies preferred bitrate (in bit/s) of compressed output bitstream in CBR mode
     *
     * "0" for automatic computation, based on input resolution and FPS:
     * 720p30: 4Mbps, 1080p30: 8.5Mbps, 1440p30: 14Mbps, 2160p30: 20Mbps
     */
    std::int32_t bitrate = 0;
    /**
     * Every x number of frames a keyframe will be inserted
     */
    std::int32_t keyframeFrequency = 30;
    /**
     * Specifies maximum bitrate (in bit/s) of compressed output bitstream in CBR mode
     *
     * "0" to follow `bitrate` setting
     */
    std::int32_t maxBitrate = 0;
    /**
     * Specifies number of B frames to be inserted
     */
    std::int32_t numBFrames = 0;
    /**
     * This options specifies how many frames are available in this node's pool.
     * Helps when receiver is slow at consuming.
     *
     * Value "0" indicates automatic number of frames assignment
     */
    std::uint32_t numFramesPool = 0;
    /**
     * Specifies max output frame size in pool.
     * Value "0" indicates auto
     */
    std::int32_t outputFrameSize = 0;
    /**
     * Encoding profile, H264, H265, MJPEG or JPEG_TURBO
     */
    Profile profile = Profile::H264_BASELINE;
    /**
     * Value between 0-100% (approximates quality)
     */
    std::int32_t quality = 80;
    /**
     * Lossless mode ([M]JPEG only)
     */
    bool lossless = false;
    /**
     * Rate control mode specifies if constant or variable bitrate should be used (H264 / H265)
     */
    RateControlMode rateCtrlMode = RateControlMode::CBR;
    /**
     * Frame rate
     */
    float frameRate = 30.0f;

    ~VideoEncoderProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(VideoEncoderProperties,
                           bitrate,
                           keyframeFrequency,
                           maxBitrate,
                           numBFrames,
                           numFramesPool,
                           outputFrameSize,
                           profile,
                           quality,
                           lossless,
                           rateCtrlMode,
                           frameRate);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::VideoEncoderProperties>;
