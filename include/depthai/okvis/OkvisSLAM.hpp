#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai/properties/OkvisSLAMProperties.hpp"
#include "depthai/utility/Pimpl.hpp"

namespace dai {
namespace node {

/**
 * @brief Visual-Inertial SLAM node powered by OKVIS2 (Open Keyframe-based Visual-Inertial SLAM).
 *
 * Performs tightly-coupled stereo visual-inertial odometry with integrated DBoW2 loop closure and
 * pose-graph / full-graph optimization. Runs on host or on-device (RVC4 / OAK4).
 *
 * On Linux ARM64, initialization and run() intersect the caller's CPU affinity with big/prime cores.
 *
 * Frames (REP-105 / REP-103, metres, right-handed):
 *  - body ("base_link"): the camera linked to `left`, axes x forward (optical axis), y left, z up.
 *  - map: gravity-aligned world frame (z up).
 *  - `transform` carries map -> body as an Odometry message with linear/angular velocity,
 *    TrackingStatus (OK / DEGRADED / LOST), and MapStatus (LOCALIZED).
 */
class OkvisSLAM : public NodeCRTP<ThreadedHostNode, OkvisSLAM> {
   public:
    /**
     * @brief Estimator and frontend tuning parameters for OkvisSLAM.
     *
     * Fields left at 0 / std::nullopt keep the platform default or the value loaded from `setConfigPath()`.
     */
    struct OkvisConfig {
        std::optional<bool> doLoopClosures;
        std::optional<bool> doFinalBa;
        std::optional<bool> enforceRealtime;
        std::optional<bool> onlineExtrinsics;
        int maxKeypoints = 0;
        double detectionThreshold = 0.0;
        double absoluteThreshold = 0.0;
        int numKeyframes = 0;
    };

    constexpr static const char* NAME = "OkvisSLAM";

    OkvisSLAM();
    ~OkvisSLAM() override;

    OkvisSLAMProperties properties;

    Subnode<node::Sync> sync{*this, "sync"};
    InputMap& inputs = sync->inputs;

    std::string leftInputName = "left";
    std::string rightInputName = "right";

    /// Left image, ImgFrame GRAY8 or RAW16, NOT rectified. The body frame is this camera.
    Input& left = inputs[leftInputName];
    /// Right image, same format and size as left.
    Input& right = inputs[rightInputName];
    /// IMUData with ACCELEROMETER_RAW and GYROSCOPE_RAW, 200 Hz or more.
    Input imu{*this, {"inIMU", DEFAULT_GROUP, false, 0, {{DatatypeEnum::IMUData, true}}}};

    /// Live map-corrected Odometry (map -> body), stamped with the left frame mid-exposure time.
    Output transform{*this, {"transform", DEFAULT_GROUP, {{DatatypeEnum::Odometry, true}}}};
    /// Left ImgFrame for matching `transform` messages whose source image is still available.
    /// Match by sequence number and the image's mid-exposure timestamp.
    Output passthrough{*this, {"imgPassthrough", DEFAULT_GROUP, {{DatatypeEnum::ImgFrame, true}}}};
    /**
     * Odometry at IMU rate (200+ Hz): latest SLAM pose propagated with bias-corrected IMU measurements.
     * Same frames as `transform` (map -> body). Status follows the latest frame (LOST if the frame is over 1 s old or an IMU gap exceeds 200 ms).
     * Delivery runs separately from estimation. The publication queue drops old messages under load.
     */
    Output imuOdom{*this, {"imuOdom", DEFAULT_GROUP, {{DatatypeEnum::Odometry, true}}}};
    /// Sparse 3D SLAM landmarks in the map frame (emitted when setPublishMapPoints(true)).
    Output mapPoints{*this, {"mapPoints", DEFAULT_GROUP, {{DatatypeEnum::PointCloudData, true}}}};

    void buildInternal() override;
    void onStart() override;

    /// Load a full OKVIS2 YAML configuration file (cameras, IMU, frontend, estimator).
    void setConfigPath(const std::string& path) {
        properties.configPath = path;
    }

    /// Apply estimator and frontend configuration overrides (fields left unset keep their current value).
    void setConfig(const OkvisConfig& config);

    /// Reset all properties (including paths, blocking, numThreads, and localTransform) to their defaults.
    void setDefaultConfig();

    /// Directory containing DBoW2 vocabulary file `small_voc.yml.gz`. Leave empty to search the environment and default locations.
    void setVocabularyDir(const std::string& dir) {
        properties.vocabularyDir = dir;
    }

    /// Enable or disable loop closure (SLAM vs VIO). Default: true.
    void setLoopClosure(bool enable) {
        properties.doLoopClosures = enable;
    }

    /// Deterministic blocking processing (true for offline dataset replay, false for live). Default: false.
    void setBlocking(bool b) {
        properties.blocking = b;
        left.setBlocking(b);
        right.setBlocking(b);
    }

    /// Number of threads for realtime/full-graph optimization and matching. 0 = platform default.
    void setNumThreads(int threads) {
        properties.numThreads = threads;
    }

    /// Publish sparse 3D landmarks on `mapPoints`. Default: false.
    void setPublishMapPoints(bool publish) {
        properties.publishMapPoints = publish;
    }

    /// Apply device EEPROM IMU calibration (when not using a YAML config). Default: true.
    void setUseImuCalibration(bool use) {
        properties.useImuCalibration = use;
    }

    /// Use board-spec IMU-camera translation (true) or calibrated (false). Default: true.
    void setUseSpecTranslation(bool use) {
        properties.useSpecTranslation = use;
    }

    /// Camera-IMU time offset added to IMU timestamps. Default: 0.
    void setImuTimeOffset(std::chrono::nanoseconds offset) {
        properties.imuTimeOffsetNs = offset.count();
    }

    /// World-frame transform applied to output poses. Default: -90 deg yaw (FLU world).
    void setLocalTransform(const std::shared_ptr<TransformData>& transform);

    /// Override the left optical camera-to-IMU transform, with translation in metres.
    void setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr);

    /// Run internal stereo Sync node on host (set true for offline dataset replay).
    void runSyncOnHost(bool runOnHost);

   private:
    class Impl;
    Pimpl<Impl> pimpl;

    void run() override;
    void stop() override;
    void initialize(const std::vector<std::shared_ptr<ImgFrame>>& frames);
    void stereoCB(std::shared_ptr<ADatatype> in);
    void imuCB(std::shared_ptr<ADatatype> imuData);

    Input inSync{*this, {"inSync", DEFAULT_GROUP, false, 0, {{DatatypeEnum::MessageGroup, true}}}};
};

}  // namespace node
}  // namespace dai
