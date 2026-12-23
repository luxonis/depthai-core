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
#include "depthai/utility/Pimpl.hpp"

namespace dai {
namespace node {

/**
 * @brief Visual-Inertial SLAM node powered by OKVIS2 (Open Keyframe-based Visual-Inertial SLAM).
 *
 * Performs tightly-coupled stereo visual-inertial odometry with integrated DBoW2 loop closure and
 * pose-graph / full-graph optimization. Runs on host or on-device (RVC4 / OAK4).
 *
 * Frames (REP-105 / REP-103, metres, right-handed):
 *  - body ("base_link"): the camera linked to `left`, axes x forward (optical axis), y left, z up.
 *  - map: gravity-aligned world frame (z up).
 *  - `transform` carries map -> body as an Odometry message with linear/angular velocity,
 *    TrackingStatus (OK / DEGRADED / LOST), and MapStatus (LOCALIZED).
 */
class OkvisSLAM : public NodeCRTP<ThreadedHostNode, OkvisSLAM> {
   public:
    constexpr static const char* NAME = "OkvisSLAM";

    OkvisSLAM();
    ~OkvisSLAM() override;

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
    /// Left ImgFrame passthrough corresponding to each `transform` message.
    Output passthrough{*this, {"imgPassthrough", DEFAULT_GROUP, {{DatatypeEnum::ImgFrame, true}}}};
    /**
     * Odometry at IMU rate (200+ Hz): latest SLAM pose propagated with bias-corrected IMU measurements.
     * Same frames as `transform` (map -> body). Status = latest frame status (LOST if frame pose is > 1 s old).
     * Never blocks the node: a slow reader drops messages.
     */
    Output imuOdom{*this, {"imuOdom", DEFAULT_GROUP, {{DatatypeEnum::Odometry, true}}}};
    /// Sparse 3D SLAM landmarks in the map frame (emitted when setPublishMapPoints(true)).
    Output mapPoints{*this, {"mapPoints", DEFAULT_GROUP, {{DatatypeEnum::PointCloudData, true}}}};

    void buildInternal() override;

    /// Load a full OKVIS2 YAML configuration file (cameras, IMU, frontend, estimator).
    void setConfigPath(const std::string& path) {
        configPath = path;
    }

    /// Directory containing DBoW2 vocabulary file `small_voc.yml.gz`.
    void setVocabularyDir(const std::string& dir) {
        vocabularyDir = dir;
    }

    /// Enable or disable loop closure (SLAM vs VIO). Default: true.
    void setLoopClosure(bool enable) {
        doLoopClosures = enable;
    }

    /// Run a final full bundle adjustment on stop(). Default: false.
    void setDoFinalBa(bool enable) {
        doFinalBa = enable;
    }

    /// Enforce realtime optimization time budget. Default: true (unless overridden by YAML).
    void setEnforceRealtime(bool enforce) {
        enforceRealtime = enforce;
    }

    /// Deterministic blocking processing (true for offline dataset replay, false for live). Default: false.
    void setBlocking(bool b) {
        blocking = b;
    }

    /// Number of threads for realtime/full-graph optimization and matching. 0 = default.
    void setNumThreads(int threads) {
        numThreads = threads;
    }

    /// Maximum keypoints per image. 0 = default.
    void setMaxKeypoints(int maxKp) {
        maxKeypoints = maxKp;
    }

    /// Uniformity radius detection threshold in pixels. <= 0 = default.
    void setDetectionThreshold(double thresh) {
        detectionThreshold = thresh;
    }

    /// Absolute Harris corner threshold (noise floor). <= 0 = default.
    void setAbsoluteThreshold(double thresh) {
        absoluteThreshold = thresh;
    }

    /// Number of keyframes in the optimization window. 0 = default.
    void setNumKeyframes(int kfs) {
        numKeyframes = kfs;
    }

    /// Enable online camera-IMU extrinsics calibration. Default: false.
    void setOnlineExtrinsics(bool enable) {
        onlineExtrinsics = enable;
    }

    /// Publish sparse 3D landmarks on `mapPoints`. Default: false.
    void setPublishMapPoints(bool publish) {
        publishMapPoints = publish;
    }

    /// Apply device EEPROM IMU calibration (when not using a YAML config). Default: true.
    void setUseImuCalibration(bool use) {
        useImuCalibration = use;
    }

    /// Use board-spec IMU-camera translation (true) or calibrated (false). Default: true.
    void setUseSpecTranslation(bool use) {
        useSpecTranslation = use;
    }

    /// Camera-IMU time offset added to IMU timestamps. Default: 0.
    void setImuTimeOffset(std::chrono::nanoseconds offset) {
        imuTimeOffsetNs = offset.count();
    }

    /// Nominal IMU update rate in Hz. Default: 200.
    void setImuUpdateRate(int rate) {
        imuUpdateRate = rate;
    }

    /// World-frame transform applied to output poses. Default: -90 deg yaw (FLU world).
    void setLocalTransform(const std::shared_ptr<TransformData>& transform);

    /// Override IMU -> left camera extrinsics.
    void setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr);

    /// Write OKVIS2's final optimized trajectory CSV on stop() to this path.
    void setFinalTrajectoryPath(const std::string& path) {
        finalTrajectoryPath = path;
    }

    /// Enable Huber-gated constant-velocity Kalman smoothing on `transform` position (orientation and `imuOdom` unchanged). Default: false.
    void setPoseSmoothing(bool enable) {
        poseSmoothing = enable;
    }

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

    bool initialized = false;
    std::string configPath;
    std::string vocabularyDir;
    std::string finalTrajectoryPath;
    std::optional<bool> doLoopClosures;
    std::optional<bool> doFinalBa;
    std::optional<bool> enforceRealtime;
    bool blocking = false;
    int numThreads = 0;
    int maxKeypoints = 0;
    double detectionThreshold = 0.0;
    double absoluteThreshold = 0.0;
    int numKeyframes = 0;
    std::optional<bool> onlineExtrinsics;
    bool publishMapPoints = false;
    bool useImuCalibration = true;
    bool useSpecTranslation = true;
    bool poseSmoothing = false;
    int64_t imuTimeOffsetNs = 0;
    int imuUpdateRate = 200;
};

}  // namespace node
}  // namespace dai
