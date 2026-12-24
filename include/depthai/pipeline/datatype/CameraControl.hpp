#pragma once

#include <chrono>
#include <unordered_map>
#include <vector>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/common/Rect.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/**
 * CameraControl message.
 * Specifies various camera control commands like:
 *
 *  - Still capture
 *
 *  - Auto/manual focus
 *
 *  - Auto/manual white balance
 *
 *  - Auto/manual exposure
 *
 *  - Anti banding
 *
 *  - ...
 *
 *  By default the camera enables 3A, with auto-focus in `CONTINUOUS_VIDEO` mode,
 *  auto-white-balance in `AUTO` mode, and auto-exposure with anti-banding for
 *  50Hz mains frequency.
 *
 */
class CameraControl : public Buffer {
   public:
    CameraControl() = default;

    enum class Command : uint8_t {
        START_STREAM = 1,
        STOP_STREAM = 2,
        STILL_CAPTURE = 3,
        MOVE_LENS = 4, /* [1] lens position: 0-255
                        */
        AF_TRIGGER = 5,
        AE_MANUAL = 6, /* [1] exposure time [us]
                        * [2] sensitivity [iso]
                        * [3] frame duration [us]
                        */
        AE_AUTO = 7,
        AWB_MODE = 8,                  /* [1] awb_mode: AutoWhiteBalanceMode
                                        */
        SCENE_MODE = 9,                /* [1] scene_mode: SceneMode
                                        */
        ANTIBANDING_MODE = 10,         /* [1] antibanding_mode: AntiBandingMode
                                        */
        EXPOSURE_COMPENSATION = 11,    /* [1] value
                                        */
        AE_LOCK = 13,                  /* [1] ae_lock_mode: bool
                                        */
        AE_TARGET_FPS_RANGE = 14,      /* [1] min_fps
                                        * [2] max_fps
                                        */
        AWB_LOCK = 16,                 /* [1] awb_lock_mode: bool
                                        */
        CAPTURE_INTENT = 17,           /* [1] capture_intent_mode: CaptureIntent
                                        */
        CONTROL_MODE = 18,             /* [1] control_mode: ControlMode
                                        */
        FRAME_DURATION = 21,           /* [1] frame_duration
                                        */
        SENSITIVITY = 23,              /* [1] iso_val
                                        */
        EFFECT_MODE = 24,              /* [1] effect_mode: EffectMode
                                        */
        AF_MODE = 26,                  /* [1] af_mode: AutoFocusMode
                                        */
        NOISE_REDUCTION_STRENGTH = 27, /* [1] value
                                        */
        SATURATION = 28,               /* [1] value
                                        */
        BRIGHTNESS = 31,               /* [1] value
                                        */
        STREAM_FORMAT = 33,            /* [1] format
                                        */
        RESOLUTION = 34,               /* [1] width
                                        * [2] height
                                        */
        SHARPNESS = 35,                /* [1] value
                                        */
        CUSTOM_USECASE = 40,           /* [1] value
                                        */
        CUSTOM_CAPT_MODE = 41,         /* [1] value
                                        */
        CUSTOM_EXP_BRACKETS = 42,      /* [1] val1
                                        * [2] val2
                                        * [3] val3
                                        */
        CUSTOM_CAPTURE = 43,           /* [1] value
                                        */
        CONTRAST = 44,                 /* [1] value
                                        */
        AE_REGION = 45,                /* [1] x
                                        * [2] y
                                        * [3] width
                                        * [4] height
                                        * [5] priority
                                        */
        AF_REGION = 46,                /* [1] x
                                        * [2] y
                                        * [3] width
                                        * [4] height
                                        * [5] priority
                                        */
        LUMA_DENOISE = 47,             /* [1] value
                                        */
        CHROMA_DENOISE = 48,           /* [1] value
                                        */
        WB_COLOR_TEMP = 49,            /* [1] value
                                        */
        EXTERNAL_TRIGGER = 50,
        AF_LENS_RANGE = 51,
        FRAME_SYNC = 52,
        STROBE_CONFIG = 53,
        STROBE_TIMINGS = 54,
        MOVE_LENS_RAW = 55, /* lens position: 0.0 - 1.0 */
        HDR = 56,
        AE_MAX_ISO = 57,
        AF_METHOD = 58,               /* [1] af_method: AutoFocusMethod
                                       */
        AF_PDAF_REFOCUS = 59,         /* [1] responsiveness: float 0..1
                                       */
        AF_IMU = 60,                  /* [1] enable: bool
                                       */
        AF_PDAF_OFFSET_LEARNING = 61, /* [1] enable: bool
                                       */
        AF_CONTRAST_REFOCUS = 62,     /* [1] responsiveness: float 0..1
                                       */
    };

    enum class AutoFocusMode : uint8_t {
        /**
         * Autofocus disabled. Suitable for manual focus
         */
        OFF = 0,
        /**
         * Basic automatic focus mode. In this mode, the lens does not move unless the autofocus trigger action is called.
         */
        AUTO,
        /**
         * Close-up focusing mode - this mode is optimized for focusing on objects very close to the camera.
         */
        MACRO,
        /**
         * In this mode, the AF algorithm modifies the lens position continually to attempt to provide a constantly-in-focus image stream.
         * The focusing behavior should be suitable for good quality video recording; typically this means slower focus movement and no overshoots.
         */
        CONTINUOUS_VIDEO,
        /**
         * In this mode, the AF algorithm modifies the lens position continually to attempt to provide a constantly-in-focus image stream.
         * The focusing behavior should be suitable for still image capture; typically this means focusing as fast as possible
         */
        CONTINUOUS_PICTURE,
        /**
         * Extended depth of field (digital focus) mode. The camera device will produce images with an extended depth of field automatically.
         * AF triggers are ignored.
         */
        EDOF,
    };

    /**
     * How autofocus finds the focus position. Phase detection (PDAF) needs a sensor module with PDAF enabled and calibrated,
     * and a sensor mode with phase detection data. Without that data every method focuses by contrast.
     */
    enum class AutoFocusMethod : uint8_t {
        /**
         * Phase detection moves the lens close to focus, then a short contrast search picks the final position.
         * The sharpest focus, with a small lens movement at the end of every search.
         */
        HYBRID = 0,
        /**
         * Contrast search only, no phase detection: every search sweeps the lens.
         */
        CONTRAST,
        /**
         * Phase detection only, no contrast search: phase detection moves the lens to focus, also in low light where HYBRID
         * falls back to a contrast search. The fastest focus and the least lens movement, for video on moving platforms;
         * HYBRID's final contrast search can land a little sharper. Refocuses only when phase detection reads the scene clearly
         * out of focus (how far: setAutoFocusPdafRefocus), so a small focus error can remain after the scene changes.
         * Scenes with little texture or very little light give phase detection little to work with; use HYBRID there.
         */
        PDAF,
    };

    enum class AutoWhiteBalanceMode : uint8_t {
        /**
         * The camera device's auto-white balance routine is disabled.
         */
        OFF = 0,
        /**
         * The camera device's auto-white balance routine is active.
         */
        AUTO,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses incandescent light as the assumed scene illumination for white
         * balance.
         */
        INCANDESCENT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses fluorescent light as the assumed scene illumination for white
         * balance.
         */
        FLUORESCENT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses warm fluorescent light as the assumed scene illumination for white
         * balance.
         */
        WARM_FLUORESCENT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses daylight light as the assumed scene illumination for white
         * balance.
         */
        DAYLIGHT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses cloudy daylight light as the assumed scene illumination for white
         * balance.
         */
        CLOUDY_DAYLIGHT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses twilight light as the assumed scene illumination for white
         * balance.
         */
        TWILIGHT,
        /**
         * The camera device's auto-white balance routine is disabled; the camera device uses shade light as the assumed scene illumination for white balance.
         */
        SHADE,
    };

    enum class SceneMode : uint8_t {
        /**
         * Indicates that no scene modes are set for a given capture request.
         */
        UNSUPPORTED = 0,
        /**
         * If face detection support exists, use face detection data for auto-focus, auto-white balance, and auto-exposure routines.
         */
        FACE_PRIORITY,
        /**
         * Optimized for photos of quickly moving objects. Similar to SPORTS scene mode.
         */
        ACTION,
        /**
         * Optimized for still photos of people.
         */
        PORTRAIT,
        /**
         * Optimized for photos of distant macroscopic objects.
         */
        LANDSCAPE,
        /**
         * Optimized for low-light settings.
         */
        NIGHT,
        /**
         * Optimized for still photos of people in low-light settings.
         */
        NIGHT_PORTRAIT,
        /**
         * Optimized for dim, indoor settings where flash must remain off.
         */
        THEATRE,
        /**
         * Optimized for bright, outdoor beach settings.
         */
        BEACH,
        /**
         * Optimized for bright, outdoor settings containing snow.
         */
        SNOW,
        /**
         * Optimized for scenes of the setting sun.
         */
        SUNSET,
        /**
         * Optimized to avoid blurry photos due to small amounts of device motion (for example: due to hand shake).
         */
        STEADYPHOTO,
        /**
         * Optimized for nighttime photos of fireworks.
         */
        FIREWORKS,
        /**
         * Optimized for photos of quickly moving people.
         */
        SPORTS,
        /**
         * Optimized for dim, indoor settings with multiple moving people.
         */
        PARTY,
        /**
         * Optimized for dim settings where the main light source is a candle.
         */
        CANDLELIGHT,
        /**
         * Optimized for accurately capturing a photo of barcode for use by camera applications that wish to read the barcode value.
         */
        BARCODE,
    };

    enum class AntiBandingMode : uint8_t {
        /**
         * The camera device will not adjust exposure duration to avoid banding problems.
         */
        OFF = 0,
        /**
         * The camera device will adjust exposure duration to avoid banding problems with 50Hz illumination sources.
         */
        MAINS_50_HZ,
        /**
         * The camera device will adjust exposure duration to avoid banding problems with 60Hz illumination sources.
         */
        MAINS_60_HZ,
        /**
         * The camera device will automatically adapt its antibanding routine to the current illumination condition. This is the default mode if AUTO is
         * available on given camera device.
         */
        AUTO,
    };

    enum class CaptureIntent : uint8_t {
        /**
         * The goal of this request doesn't fall into the other categories. The camera device will default to preview-like behavior.
         */
        CUSTOM = 0,
        /**
         * This request is for a preview-like use case.
         */
        PREVIEW,
        /**
         * This request is for a still capture-type use case.
         */
        STILL_CAPTURE,
        /**
         * This request is for a video recording use case.
         */
        VIDEO_RECORD,
        /**
         * This request is for a video snapshot (still image while recording video) use case.
         * The camera device should take the highest-quality image possible (given the other settings)
         * without disrupting the frame rate of video recording.
         */
        VIDEO_SNAPSHOT,
        /**
         * This request is for a ZSL usecase; the application will stream full-resolution images and reprocess one or several later for a final capture.
         */
        ZERO_SHUTTER_LAG,
    };

    enum class ControlMode : uint8_t {
        /**
         * Full application control of pipeline. All control by the device's metering and focusing (3A) routines is disabled.
         */
        OFF = 0,
        /**
         * Use settings for each individual 3A routine. Manual control of capture parameters is disabled.
         */
        AUTO,
        /**
         * Use a specific scene mode. Enabling this disables Auto-Exposure, AWB and AF controls;
         */
        USE_SCENE_MODE,
    };

    enum class EffectMode : uint8_t {
        /**
         *  No color effect will be applied.
         */
        OFF = 0,
        /**
         * A "monocolor" effect where the image is mapped into a single color. This will typically be grayscale.
         */
        MONO,
        /**
         * A "photo-negative" effect where the image's colors are inverted.
         */
        NEGATIVE,
        /**
         * A "solarisation" effect (Sabattier effect) where the image is wholly or partially reversed in tone.
         */
        SOLARIZE,
        /**
         * A "sepia" effect where the image is mapped into warm gray, red, and brown tones.
         */
        SEPIA,
        /**
         * A "posterization" effect where the image uses discrete regions of tone rather than a continuous gradient of tones.
         */
        POSTERIZE,
        /**
         * A "whiteboard" effect where the image is typically displayed as regions of white, with black or grey details.
         */
        WHITEBOARD,
        /**
         * A "blackboard" effect where the image is typically displayed as regions of black, with white or grey details.
         */
        BLACKBOARD,
        /**
         * An "aqua" effect where a blue hue is added to the image.
         */
        AQUA,
    };

    enum class FrameSyncMode : int8_t {
        AUTO = -1,
        OFF = 0,
        OUTPUT,
        INPUT,
        TIME_PTP,
        // TODO soft sync modes?
    };

    struct ManualExposureParams {
        uint32_t exposureTimeUs;
        uint32_t sensitivityIso;
        uint32_t frameDurationUs;

        DEPTHAI_SERIALIZE_DECL(ManualExposureParams, exposureTimeUs, sensitivityIso, frameDurationUs);
    };

    struct RegionParams {
        uint16_t x;
        uint16_t y;
        uint16_t width;
        uint16_t height;
        // Set to 1 for now. TODO
        uint32_t priority;

        DEPTHAI_SERIALIZE_DECL(RegionParams, x, y, width, height, priority);
    };

    struct StrobeTimings {
        /// Start offset in microseconds, relative to exposure window
        int32_t exposureBeginOffsetUs;
        /// End offset in microseconds, relative to exposure window
        int32_t exposureEndOffsetUs;
        /// Fixed duration in microseconds. If set (non-zero), overrides `exposureEndOffsetUs`
        uint32_t durationUs;

        DEPTHAI_SERIALIZE_DECL(StrobeTimings, exposureBeginOffsetUs, exposureEndOffsetUs, durationUs);
    };

    struct StrobeConfig {
        /// Enable strobe output
        uint8_t enable;
        /// 1 for normal polarity (high-active), 0 otherwise
        uint8_t activeLevel;
        /// GPIO number to drive, or -1 if sensor driven
        int8_t gpioNumber;

        DEPTHAI_SERIALIZE_DECL(StrobeConfig, enable, activeLevel, gpioNumber);
    };

    /**
     * Set a command to capture a still image
     */
    CameraControl& setCaptureStill(bool capture);

    /**
     * Set a command to start streaming
     */
    CameraControl& setStartStreaming();

    /**
     * Set a command to stop streaming
     */
    CameraControl& setStopStreaming();

    /**
     * Set a command to enable external trigger snapshot mode
     *
     * A rising edge on the sensor FSIN pin will make it capture a sequence of
     * `numFramesBurst` frames. First `numFramesDiscard` will be skipped as
     * configured (can be set to 0 as well), as they may have degraded quality
     */
    CameraControl& setExternalTrigger(int numFramesBurst, int numFramesDiscard);

    /**
     * Set the frame sync mode for continuous streaming operation mode,
     * translating to how the camera pin FSIN/FSYNC is used: auto/input/output/disabled
     */
    CameraControl& setFrameSyncMode(FrameSyncMode mode);

    /**
     * Enable STROBE output on sensor pin, optionally configuring the polarity.
     * Note: for many sensors the polarity is high-active and not configurable
     */
    CameraControl& setStrobeSensor(int activeLevel = 1);

    /**
     * Enable STROBE output driven by a MyriadX GPIO, optionally configuring the polarity
     * This normally requires a FSIN/FSYNC/trigger input for MyriadX (usually GPIO 41),
     * to generate timings
     */
    CameraControl& setStrobeExternal(int gpioNumber, int activeLevel = 1);

    // TODO API to set strobe line directly high/low (not following the exposure window)
    // TODO API to set strobe timings, as offsets in relation to exposure window, or fixed duration

    /**
     * Disable STROBE output
     */
    CameraControl& setStrobeDisable();

    /**
     * Set a command to specify autofocus mode. Default `CONTINUOUS_VIDEO`
     */
    CameraControl& setAutoFocusMode(AutoFocusMode mode);

    /**
     * Set a command to trigger autofocus
     */
    CameraControl& setAutoFocusTrigger();

    /**
     * Set autofocus lens range, `infinityPosition < macroPosition`, valid values `0..255`.
     * May help to improve autofocus in case the lens adjustment is not typical/tuned
     */
    CameraControl& setAutoFocusLensRange(int infinityPosition, int macroPosition);

    /**
     * Set a command to specify the autofocus method. Default `HYBRID`.
     * RVC4 only; RVC2 always focuses by contrast.
     */
    CameraControl& setAutoFocusMethod(AutoFocusMethod method);

    /**
     * Set a command to set how readily continuous autofocus refocuses on phase detection, `0..1` (clamped). 0 refocuses almost
     * never, only when phase detection reads the scene far out of focus; 1 on the smallest defocus or scene change, i.e. very
     * often. Default 0.5: with `HYBRID`, refocus on every scene change, also when phase detection reads the new scene as in
     * focus (e.g. after the camera turns to a new target at a similar distance); scene changes come from the contrast monitor,
     * see setAutoFocusContrastRefocus. With `PDAF` there is no contrast monitor: only a phase detection defocus starts a
     * refocus, and this sets how large it has to be. No effect with the `CONTRAST` method, or in a sensor mode without phase
     * detection data. RVC4 only.
     */
    CameraControl& setAutoFocusPdafRefocus(float responsiveness);

    /**
     * Set a command to set how readily continuous autofocus refocuses on a scene change seen by the contrast monitor (image
     * change, gyroscope), `0..1` (clamped). 0 refocuses almost never, 1 on the smallest change, i.e. very often. Default 0.5:
     * the camera tuning. It decides with the `CONTRAST` method, and with `HYBRID` while phase detection is unsure or not
     * confident (dark scenes, bright lights in the focus region), see setAutoFocusPdafRefocus. With `PDAF` it only acts in a
     * sensor mode without phase detection data. RVC4 only.
     */
    CameraControl& setAutoFocusContrastRefocus(float responsiveness);

    /**
     * Set a command to use the device IMU (gyroscope) in autofocus: searches started during a camera rotation wait for it to end.
     * Default on. Turn it off when the camera is not rigidly mounted with the device, e.g. a module on a cable.
     * RVC4 only, needs an OS that feeds the IMU to the camera stack.
     */
    CameraControl& setAutoFocusImu(bool enable);

    /**
     * Set a command to learn the phase detection offset from contrast searches during the session. Default off.
     * For static cameras only: on a moving camera it learns wrong offsets. Needs the `HYBRID` method: it learns from
     * contrast searches, which `PDAF` does not make.
     * Pipeline start only (Camera::initialControl), runtime changes are ignored. RVC4 only.
     */
    CameraControl& setAutoFocusPdafOffsetLearning(bool enable);

    /**
     * Set a command to specify focus region in pixels.
     * Note: the region is in pixels of the source frame of the camera's frames, ImgTransformation::getSourceSize(), whatever
     * the size of its outputs; on RVC4 that is the sensor's full resolution. To set the region from a rectangle in a frame,
     * use setAutoFocusRegion(const Rect&, const ImgTransformation&).
     * @param startX X coordinate of top left corner of region
     * @param startY Y coordinate of top left corner of region
     * @param width Region width
     * @param height Region height
     */
    CameraControl& setAutoFocusRegion(uint16_t startX, uint16_t startY, uint16_t width, uint16_t height);

    /**
     * Set a command to specify focus region from a rectangle in a frame.
     * The rectangle is mapped to the frame's source with ImgTransformation::invTransformRect(), clamped to the source and
     * set as with setAutoFocusRegion(uint16_t, uint16_t, uint16_t, uint16_t).
     * @param rect Region in pixels of the frame, or normalized to the frame's size
     * @param transformation The frame's transformation, from ImgFrame::getTransformation() or ImgDetections::getTransformation()
     * @throws std::invalid_argument if the region is empty, the transformation has no size or the region lies outside the source frame
     */
    CameraControl& setAutoFocusRegion(const Rect& rect, const ImgTransformation& transformation);

    /**
     * Set a command to specify manual focus position
     * @param lensPosition specify lens position 0..255
     */
    CameraControl& setManualFocus(uint8_t lensPosition);

    /**
     * Set a command to specify manual focus position (more precise control).
     *
     * @param lensPositionRaw specify lens position 0.0f .. 1.0f
     * @return CameraControl&
     */
    CameraControl& setManualFocusRaw(float lensPositionRaw);

    /**
     * Set a command to enable auto exposure
     */
    CameraControl& setAutoExposureEnable();

    /**
     * Set a command to stop the auto-exposure algorithm. The latest AE sensor configuration is kept.
     * @param lock Auto exposure lock mode enabled or disabled
     */
    CameraControl& setAutoExposureLock(bool lock);

    /**
     * Set a command to specify auto exposure region in pixels.
     * Note: the region is in pixels of the source frame of the camera's frames, ImgTransformation::getSourceSize(), whatever
     * the size of its outputs; on RVC4 that is the sensor's full resolution. To set the region from a rectangle in a frame,
     * use setAutoExposureRegion(const Rect&, const ImgTransformation&).
     * @param startX X coordinate of top left corner of region
     * @param startY Y coordinate of top left corner of region
     * @param width Region width
     * @param height Region height
     */
    CameraControl& setAutoExposureRegion(uint16_t startX, uint16_t startY, uint16_t width, uint16_t height);

    /**
     * Set a command to specify auto exposure region from a rectangle in a frame.
     * The rectangle is mapped to the frame's source with ImgTransformation::invTransformRect(), clamped to the source and
     * set as with setAutoExposureRegion(uint16_t, uint16_t, uint16_t, uint16_t).
     * @param rect Region in pixels of the frame, or normalized to the frame's size
     * @param transformation The frame's transformation, from ImgFrame::getTransformation() or ImgDetections::getTransformation()
     * @throws std::invalid_argument if the region is empty, the transformation has no size or the region lies outside the source frame
     */
    CameraControl& setAutoExposureRegion(const Rect& rect, const ImgTransformation& transformation);

    /**
     * Set a command to specify auto exposure compensation. This modifies the brightness target with positive numbers making the image brighter and negative
     * numbers making the image darker.
     * @param compensation Compensation value between -9..9, default 0
     */
    CameraControl& setAutoExposureCompensation(int compensation);

    /**
     * Set a command to specify the maximum exposure time limit for auto-exposure. By default
     * the AE algorithm prioritizes increasing exposure over ISO, up to around frame-time
     * (subject to further limits imposed by anti-banding)
     * @param maxExposureTimeUs Maximum exposure time in microseconds
     */
    CameraControl& setAutoExposureLimit(uint32_t maxExposureTimeUs);

    /**
     * Set a command to specify the maximum exposure time limit for auto-exposure. By default
     * the AE algorithm prioritizes increasing exposure over ISO, up to around frame-time
     * (subject to further limits imposed by anti-banding)
     * @param maxExposureTime Maximum exposure time
     */
    CameraControl& setAutoExposureLimit(std::chrono::microseconds maxExposureTime);

    /**
     * Set a command to specify the maximum ISO sensitivity limit for auto-exposure.
     * This limits the AE algorithm from increasing sensitivity beyond a certain point
     * and can help to reduce noise in low-light conditions.
     * @param aeMaxISO Maximum ISO
     */
    CameraControl& setAutoExposureMaxISO(uint32_t aeMaxISO);

    /**
     * Set a command to specify anti-banding mode. Anti-banding / anti-flicker
     * works in auto-exposure mode, by controlling the exposure time to be applied
     * in multiples of half the mains period, for example in multiple of 10ms
     * for 50Hz (period 20ms) AC-powered illumination sources.
     *
     * If the scene would be too bright for the smallest exposure step
     * (10ms in the example, with ISO at a minimum of 100), anti-banding is not effective.
     *
     * @param mode Anti-banding mode to use. Default: `MAINS_50_HZ`
     */
    CameraControl& setAntiBandingMode(AntiBandingMode mode);

    /**
     * Set a command to manually specify exposure
     * @param exposureTimeUs Exposure time in microseconds
     * @param sensitivityIso Sensitivity as ISO value, usual range 100..1600
     */
    CameraControl& setManualExposure(uint32_t exposureTimeUs, uint32_t sensitivityIso);

    /**
     * Set a command to manually specify exposure
     * @param exposureTime Exposure time
     * @param sensitivityIso Sensitivity as ISO value, usual range 100..1600
     */
    CameraControl& setManualExposure(std::chrono::microseconds exposureTime, uint32_t sensitivityIso);

    /**
     * Set a command to specify auto white balance mode
     * @param mode Auto white balance mode to use. Default `AUTO`
     */
    CameraControl& setAutoWhiteBalanceMode(AutoWhiteBalanceMode mode);

    /**
     * Set a command to specify auto white balance lock
     * @param lock Auto white balance lock mode enabled or disabled
     */
    CameraControl& setAutoWhiteBalanceLock(bool lock);

    /**
     * Set a command to manually specify white-balance color correction
     * @param colorTemperatureK Light source color temperature in kelvins, range 1000..12000
     */
    CameraControl& setManualWhiteBalance(int colorTemperatureK);

    /**
     * Set a command to adjust image brightness
     * @param value Brightness, range -10..10, default 0
     */
    CameraControl& setBrightness(int value);

    /**
     * Set a command to adjust image contrast
     * @param value Contrast, range -10..10, default 0
     */
    CameraControl& setContrast(int value);

    /**
     * Set a command to adjust image saturation
     * @param value Saturation, range -10..10, default 0
     */
    CameraControl& setSaturation(int value);

    /**
     * Set a command to adjust image sharpness
     * @param value Sharpness, range 0..4, default 1
     */
    CameraControl& setSharpness(int value);

    /**
     * Set a command to adjust luma denoise amount
     * @param value Luma denoise amount, range 0..4, default 1
     */
    CameraControl& setLumaDenoise(int value);

    /**
     * Set a command to adjust chroma denoise amount
     * @param value Chroma denoise amount, range 0..4, default 1
     */
    CameraControl& setChromaDenoise(int value);

    /**
     * Set a command to specify scene mode
     * @param mode Scene mode
     */
    CameraControl& setSceneMode(SceneMode mode);

    /**
     * Set a command to specify effect mode
     * @param mode Effect mode
     */
    CameraControl& setEffectMode(EffectMode mode);

    /**
     * Set a miscellaneous control. The controls set by this function get appended
     * to a list, processed after the standard controls
     * @param control Control name
     * @param value Value as a string
     */
    CameraControl& setMisc(std::string control, std::string value);

    /**
     * Set a miscellaneous control. The controls set by this function get appended
     * to a list, processed after the standard controls
     * @param control Control name
     * @param value Value as an integer number
     */
    CameraControl& setMisc(const std::string& control, int value);

    /**
     * Set a miscellaneous control. The controls set by this function get appended
     * to a list, processed after the standard controls
     * @param control Control name
     * @param value Value as a floating point number
     */
    CameraControl& setMisc(const std::string& control, float value);

    /**
     * Clear the list of miscellaneous controls set by `setControl`
     */
    void clearMiscControls();

    /**
     * Get the list of miscellaneous controls set by `setControl`
     * @returns A list of <key, value> pairs as strings
     */
    std::vector<std::pair<std::string, std::string>> getMiscControls() const;

    /**
     * Set a command to specify control mode
     * @param mode Control mode
     */
    CameraControl& setControlMode(ControlMode mode);

    /**
     * Whether or not to enable HDR (High Dynamic Range) mode
     * @param enable True to enable HDR mode, false to disable
     */
    CameraControl& setHdr(bool enable);

    /**
     * Set a command to specify capture intent mode
     * @param mode Capture intent mode
     */
    CameraControl& setCaptureIntent(CaptureIntent mode);

    /**
     * Check whether command to capture a still is set
     * @returns True if capture still command is set
     */
    bool getCaptureStill() const;

    /**
     * Retrieves exposure time
     */
    std::chrono::microseconds getExposureTime() const;

    /**
     * Retrieves sensitivity, as an ISO value
     */
    int getSensitivity() const;

    /**
     * Retrieves lens position, range 0..255. Returns -1 if not available
     */
    int getLensPosition() const;

    /**
     * Whether or not HDR (High Dynamic Range) mode is enabled
     * @returns True if HDR mode is enabled, false otherwise
     */
    bool getHdr() const;

    uint64_t cmdMask = 0;

    AutoFocusMode autoFocusMode = AutoFocusMode::CONTINUOUS_VIDEO;

    /**
     * Lens/VCM position, range: 0..255. Used with `autoFocusMode = OFF`.
     * With current IMX378 modules:
     * - max 255: macro focus, at 8cm distance
     * - infinite focus at about 120..130 (may vary from module to module)
     * - lower values lead to out-of-focus (lens too close to the sensor array)
     */
    uint8_t lensPosition = 0;
    float lensPositionRaw = 0;

    uint8_t lensPosAutoInfinity, lensPosAutoMacro;

    AutoFocusMethod autoFocusMethod = AutoFocusMethod::HYBRID;
    float autoFocusPdafRefocus = 0.5f;
    float autoFocusContrastRefocus = 0.5f;
    bool autoFocusImu = true;
    bool autoFocusPdafOffsetLearning = false;

    ManualExposureParams expManual;
    RegionParams aeRegion, afRegion;
    AutoWhiteBalanceMode awbMode;
    SceneMode sceneMode;
    AntiBandingMode antiBandingMode;
    CaptureIntent captureIntent;
    ControlMode controlMode;
    EffectMode effectMode;
    FrameSyncMode frameSyncMode = FrameSyncMode::AUTO;
    StrobeConfig strobeConfig;
    StrobeTimings strobeTimings;
    uint32_t aeMaxExposureTimeUs;
    uint32_t aeMaxISO;
    bool aeLockMode{false};
    bool awbLockMode{false};
    int8_t expCompensation;     //  -9 ..  9
    int8_t brightness;          // -10 .. 10
    int8_t contrast;            // -10 .. 10
    int8_t saturation;          // -10 .. 10
    uint8_t sharpness;          //   0 ..  4
    uint8_t lumaDenoise = 0;    //   0 ..  4
    uint8_t chromaDenoise = 0;  //   0 ..  4
    uint16_t wbColorTemp;       // 1000 .. 12000
    uint8_t lowPowerNumFramesBurst;
    uint8_t lowPowerNumFramesDiscard;
    bool enableHdr{false};
    std::vector<std::pair<std::string, std::string>> miscControls;

    void setCommand(Command cmd, bool value = true) {
        uint64_t mask = 1ull << (uint8_t)cmd;
        if(value) {
            cmdMask |= mask;
        } else {
            cmdMask &= ~mask;
        }
    }
    void clearCommand(Command cmd) {
        setCommand(cmd, false);
    }
    bool getCommand(Command cmd) const {
        return !!(cmdMask & (1ull << (uint8_t)cmd));
    }

    ~CameraControl() override;
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::CameraControl;
    }

    DEPTHAI_SERIALIZE_DECL(CameraControl,
                           cmdMask,
                           autoFocusMode,
                           lensPosition,
                           lensPositionRaw,
                           lensPosAutoInfinity,
                           lensPosAutoMacro,
                           expManual,
                           aeRegion,
                           afRegion,
                           awbMode,
                           sceneMode,
                           antiBandingMode,
                           aeLockMode,
                           awbLockMode,
                           captureIntent,
                           controlMode,
                           effectMode,
                           frameSyncMode,
                           strobeConfig,
                           strobeTimings,
                           aeMaxExposureTimeUs,
                           aeMaxISO,
                           expCompensation,
                           brightness,
                           contrast,
                           saturation,
                           sharpness,
                           lumaDenoise,
                           chromaDenoise,
                           wbColorTemp,
                           lowPowerNumFramesBurst,
                           lowPowerNumFramesDiscard,
                           enableHdr,
                           miscControls,
                           autoFocusMethod,
                           autoFocusPdafRefocus,
                           autoFocusImu,
                           autoFocusPdafOffsetLearning,
                           autoFocusContrastRefocus);
    /**
     * Retrieves lens position, range 0.0f..1.0f.
     */
    float getLensPositionRaw() const;
};

}  // namespace dai
