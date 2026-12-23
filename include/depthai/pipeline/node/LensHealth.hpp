#pragma once

#include <memory>
#include <optional>

#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/datatype/LensHealthConfig.hpp"
#include "depthai/properties/LensHealthProperties.hpp"

namespace dai {
namespace node {

/**
 * Lightweight camera and stereo health monitoring node.
 *
 * Detects defocus/blur, glare/overexposure, dark/blocked lenses, uniform occlusion,
 * persistent lens dirt/smudges (only while ego-motion is reported via inputFeatures),
 * and stereo depth/confidence degradation.
 * Runs on RVC4 ARM64 CPU by default, and on the host for RVC2 or device-free pipelines.
 */
class LensHealth : public DeviceNodeCRTP<DeviceNode, LensHealth, LensHealthProperties>, public HostRunnable {
   private:
    std::optional<bool> runOnHostVar;

   protected:
    Properties& getProperties() override;

   public:
    constexpr static const char* NAME = "LensHealth";
    using DeviceNodeCRTP::DeviceNodeCRTP;

    /** Construct with default health thresholds. */
    LensHealth() = default;
    /** Construct from serialized properties (used by the device runtime). */
    explicit LensHealth(std::unique_ptr<Properties> props);
    ~LensHealth() override;

    /** Initial configuration used until a message arrives on inputConfig. */
    std::shared_ptr<LensHealthConfig> initialConfig = std::make_shared<LensHealthConfig>();

    /** Required input image frame (GRAY8, RAW8, NV12, NV21, YUV4xx planar directly; BGR/RGB with OpenCV). */
    Input inputImage{*this, {"inputImage", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::ImgFrame, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    /** Optional non-blocking RAW16 stereo depth frame for valid-pixel fill rate monitoring. */
    Input inputDepth{*this, {"inputDepth", DEFAULT_GROUP, false, 2, {{{DatatypeEnum::ImgFrame, false}}}, false}};
    /** Optional non-blocking RAW8/GRAY8 stereo confidence map for mean confidence monitoring. */
    Input inputConfidence{*this, {"inputConfidence", DEFAULT_GROUP, false, 2, {{{DatatypeEnum::ImgFrame, false}}}, false}};
    /** Optional non-blocking tracked features used to gate persistent dirt detection on ego-motion. */
    Input inputFeatures{*this, {"inputFeatures", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::TrackedFeatures, false}}}, false}};
    /** Optional runtime configuration message. */
    Input inputConfig{*this, {"inputConfig", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::LensHealthConfig, false}}}, false}};

    /** Health report emitted for each analyzed frame. */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::LensHealthReport, false}}}}};
    /** Input image forwarded after receipt (including skipped frames when processEveryNFrames > 1). */
    Output passthrough{*this, {"passthrough", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /** Specify whether to wait until a configuration message arrives on inputConfig before processing each frame. */
    LensHealth& setWaitForConfigInput(bool wait);
    /** Return whether the node waits for a config message on inputConfig. */
    bool getWaitForConfigInput() const;

    /** Override automatic placement between host and RVC4 device execution. */
    LensHealth& setRunOnHost(bool runOnHost);
    /** Return true when running on host (always true on RVC2 and device-free pipelines). */
    bool runOnHost() const override;

    /** Validate initial configuration before starting. */
    void buildStage1() override;
    /** Process incoming frames and emit LensHealthReport messages. */
    void run() override;
};

}  // namespace node
}  // namespace dai
