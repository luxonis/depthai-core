#pragma once
#define SOPHUS_USE_BASIC_LOGGING

#include <chrono>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/Odometry.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai/properties/BasaltVIOProperties.hpp"
#include "depthai/utility/Pimpl.hpp"

namespace dai {
namespace node {

/**
 * @brief Visual-inertial odometry on a stereo pair and an IMU (Basalt).
 *
 * Where it runs: on the host by default. setRunOnHost(false) runs it in the RVC4 firmware (left, right and imu
 * from that device); automatic mode does not pick the device yet, because its latency tail is still above the host's.
 * Outputs are identical.
 *
 * Frames (REP-105 / REP-103, metres, right-handed):
 *  - body ("base_link"): the camera linked to `left`, axes x forward (optical axis), y left, z up.
 *  - odom: fixed to the world, z up along gravity. The pose is continuous: it never jumps, and it drifts.
 *    After a LOST episode the pose continues from the last good pose.
 *  - `transform` and `imuOdom` carry odom -> body.
 *
 * Status (Odometry::status), the tracker confidence:
 *  - OK: 15 or more features tracked in the left image.
 *  - DEGRADED: fewer than 15. The pose is IMU-driven.
 *  - LOST: the estimator diverged (non-finite state, speed over 10 m/s, gyro bias over 0.2 rad/s, or accel bias over
 *    0.5 m/s^2 again within 2 s of a restart) and is being reset. The last good pose is held and velocity is 0.
 *  An accel bias over 0.5 m/s^2 alone restarts the estimator from the current pose and velocity, without LOST.
 *  - No message at all: the node has not produced its first pose.
 *  mapStatus is always NONE.
 *
 * Covariance: not available. See Odometry.
 */
class BasaltVIO : public DeviceNodeCRTP<DeviceNode, BasaltVIO, BasaltVIOProperties>, public HostRunnable {
   public:
    enum class LinearizationType { ABS_QR, ABS_SC, REL_SC };
    enum class MatchingGuessType { SAME_PIXEL, REPROJ_FIX_DEPTH, REPROJ_AVG_DEPTH };
    enum class KeyframeMargCriteria { KF_MARG_DEFAULT, KF_MARG_FORWARD_VECTOR };

    struct VioConfig {
        std::string optical_flow_type;
        int optical_flow_detection_grid_size;
        int optical_flow_detection_num_points_cell;
        int optical_flow_detection_min_threshold;
        int optical_flow_detection_max_threshold;
        bool optical_flow_detection_nonoverlap;
        float optical_flow_max_recovered_dist2;
        int optical_flow_pattern;
        int optical_flow_max_iterations;
        int optical_flow_levels;
        float optical_flow_epipolar_error;
        int optical_flow_skip_frames;
        MatchingGuessType optical_flow_matching_guess_type;
        float optical_flow_matching_default_depth;
        float optical_flow_image_safe_radius;                    // Use to mask black corners in cameras
        bool optical_flow_recall_enable;                         // Enable feature/landmark recall
        bool optical_flow_recall_all_cams;                       // Recall in all cameras, not just cam0
        bool optical_flow_recall_num_points_cell;                // Respect gridcell feature limit
        bool optical_flow_recall_over_tracking;                  // Always perform recall, even on already tracked features
        bool optical_flow_recall_update_patch_viewpoint;         // Update feature patch when successfully recalled
        float optical_flow_recall_max_patch_dist;                // Maximum distance in % of width to accept a recall, or 0
        std::vector<float> optical_flow_recall_max_patch_norms;  // Maximum patch residual norm to accept a recall

        LinearizationType vio_linearization_type;
        bool vio_sqrt_marg;

        int vio_max_states;
        int vio_max_kfs;
        int vio_min_frames_after_kf;
        float vio_new_kf_keypoints_thresh;
        bool vio_debug;
        bool vio_extended_logging;

        int vio_max_iterations;

        double vio_obs_std_dev;
        double vio_obs_huber_thresh;
        double vio_min_triangulation_dist;

        bool vio_enforce_realtime;

        bool vio_use_lm;
        double vio_lm_lambda_initial;
        double vio_lm_lambda_min;
        double vio_lm_lambda_max;

        bool vio_scale_jacobian;

        double vio_init_pose_weight;
        double vio_init_ba_weight;
        double vio_init_bg_weight;

        bool vio_marg_lost_landmarks;
        bool vio_fix_long_term_keyframes;
        double vio_kf_marg_feature_ratio;
        KeyframeMargCriteria vio_kf_marg_criteria;

        /// Zero-velocity update: while still (IMU scatter < mult * noise and median flow < max px over the window),
        /// hold the pose and velocity, and let the biases absorb the IMU error.
        bool vio_zupt_enable = true;  // the node default, see setDefaultVIOConfig
        double vio_zupt_window_s = 0.5;
        double vio_zupt_noise_mult = 3.0;
        double vio_zupt_max_flow_px = 0.5;

        double mapper_obs_std_dev;
        double mapper_obs_huber_thresh;
        int mapper_detection_num_points;
        double mapper_num_frames_to_match;
        double mapper_frames_to_match_threshold;
        double mapper_min_matches;
        double mapper_ransac_threshold;
        double mapper_min_track_length;
        double mapper_max_hamming_distance;
        double mapper_second_best_test_ratio;
        int mapper_bow_num_bits;
        double mapper_min_triangulation_dist;
        bool mapper_no_factor_weights;
        bool mapper_use_factors;

        bool mapper_use_lm;
        double mapper_lm_lambda_min;
        double mapper_lm_lambda_max;
    };
    constexpr static const char* NAME = "BasaltVIO";
    using DeviceNodeCRTP::DeviceNodeCRTP;
    BasaltVIO();
    explicit BasaltVIO(std::unique_ptr<Properties> props);
    ~BasaltVIO() override;

    Subnode<node::Sync> sync{*this, "sync"};

    std::string leftInputName = "left";
    std::string rightInputName = "right";

    void buildInternal() override;
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4  // the firmware creates no subnodes: the Sync is a node of its own there
    InputMap& inputs = sync->inputs;
    /// Left image, ImgFrame GRAY8 or RAW16, NOT rectified. The body frame is this camera.
    Input& left = inputs[leftInputName];
    /// Right image, same format and size as left.
    Input& right = inputs[rightInputName];
#endif
    /// IMUData with ACCELEROMETER_RAW and GYROSCOPE_RAW, 200 Hz or more.
    Input imu{*this, {"inIMU", DEFAULT_GROUP, false, 0, {{DatatypeEnum::IMUData, true}}}};

    /**
     * Odometry, one message per stereo frame. Timestamp = mid-exposure of that frame (getTimestamp: host clock,
     * getTimestampDevice: device clock). sequenceNum = sequence number of the left frame.
     */
    Output transform{*this, {"transform", DEFAULT_GROUP, {{DatatypeEnum::Odometry, true}}}};
    /// The left ImgFrame of each `transform` message; match the two by sequenceNum.
    Output passthrough{*this, {"imgPassthrough", DEFAULT_GROUP, {{DatatypeEnum::ImgFrame, true}}}};
    /**
     * Odometry at IMU rate: one message per IMU sample, the latest frame pose propagated with the IMU to that sample
     * and stamped with its (offset-corrected) time. Same frames as `transform`. Status = status of the latest frame
     * pose; LOST also when that pose is older than 1 s (no frames arriving). Starts after the first frame pose.
     * Never blocks the node: a slow reader loses messages.
     */
    Output imuOdom{*this, {"imuOdom", DEFAULT_GROUP, {{DatatypeEnum::Odometry, true}}}};

    /// Force host (true) or device (false) execution. Default: automatic, see the class comment.
    /// setRunOnHost(false) throws at pipeline start without an RVC4 device with VIO firmware, or with setCalibrationPath.
    void setRunOnHost(bool runOnHost);
    /// Where the node runs. Final once the pipeline is built.
    bool runOnHost() const override;
    void buildStage1() override;

    /**
     * Camera-IMU time offset, added to every IMU sample timestamp before the estimator and imuOdom use it:
     * t_used = t_imu_stamp + offset. Positive when the IMU stamps are early against the frame stamps.
     * Default 0.
     */
    void setImuTimeOffset(std::chrono::nanoseconds offset);

    /// Nominal IMU rate in Hz, default 200 (the rate the examples request; RVC2 and RVC4 IMUs both deliver it).
    /// Only a fallback: after 50 samples the node uses the measured rate.
    void setImuUpdateRate(int rate) {
        properties.imuUpdateRate = rate;
    }
    /// Reads the Basalt config file now (JSON, the format of Basalt's VioConfig::save). It must hold every key except the
    /// newer optional ones (vio_zupt_*, optical_flow_detection_retry_frames, num_threads); setNumThreads wins over num_threads.
    void setConfigPath(const std::string& path);
    /// Replace the whole Basalt config. Every field is used, so set them all; setDefaultVIOConfig lists the defaults.
    void setConfig(const VioConfig& config);
    /**
     * Use a Basalt calibration JSON (any Basalt camera model) instead of the device calibration.
     * Needed for host-only pipelines, e.g. replaying a dataset.
     */
    void setCalibrationPath(const std::string& path) {
        properties.calibrationPath = path;
    }
    /**
     * Apply the device's factory IMU calibration (EEPROM scale, misalignment and bias) to the IMU input. Default true.
     * The IMU input must be RAW (ACCELEROMETER_RAW, GYROSCOPE_RAW): the node applies the extrinsics itself.
     */
    void setUseImuCalibration(bool use) {
        properties.useImuCalibration = use;
    }
    /**
     * TBB threads for each of Basalt's two worker threads (optical flow, estimator). Default 1: two busy threads.
     * 0 = all cores. Scoped to this node. On the device the two workers are pinned to the big cores.
     */
    void setNumThreads(int numThreads) {
        properties.numThreads = numThreads;
    }
    /// Camera-IMU translation from the board spec (true, default) or from the per-device calibration (false).
    /// Default true: the spec value is the same on every unit; whether the calibrated one is better is not measured yet.
    void setUseSpecTranslation(bool use) {
        properties.useSpecTranslation = use;
    }
    /// Transform applied to the output poses (Basalt world -> output world). Default: a -90 deg yaw, so the output
    /// world is FLU (x forward, y left, z up) at the first pose; the first pose is not reset to identity.
    void setLocalTransform(const std::shared_ptr<TransformData>& transform);
    /// IMU -> left camera extrinsics, overriding the device calibration. Default: the device calibration.
    void setImuExtrinsics(const std::shared_ptr<TransformData>& imuExtr);
    /// Basalt accel intrinsics, applied after the EEPROM correction: bias(3), then lower-triangular scale offsets
    /// (0,0) (1,0) (2,0) (1,1) (2,1) (2,2); identity is added by Basalt.
    void setAccelBias(const std::vector<double>& accelBias);
    /// White-noise standard deviation per axis, m/s^2/sqrt(Hz). Pass the standard deviation itself, not the variance.
    void setAccelNoiseStd(const std::vector<double>& accelNoiseStd);
    /// Basalt gyro intrinsics, applied after the EEPROM correction: bias(3), then 3x3 scale offsets column by column;
    /// identity is added by Basalt.
    void setGyroBias(const std::vector<double>& gyroBias);
    /// White-noise standard deviation per axis, rad/s/sqrt(Hz). Pass the standard deviation itself, not the variance.
    void setGyroNoiseStd(const std::vector<double>& gyroNoiseStd);
    /// Bias random walk per axis, m/s^3/sqrt(Hz).
    void setAccelBiasStd(const std::vector<double>& accelBiasStd);
    /// Bias random walk per axis, rad/s^2/sqrt(Hz).
    void setGyroBiasStd(const std::vector<double>& gyroBiasStd);
    /// IMU model whose measured gyro bias random walk replaces Basalt's generic default (measured: "BNO086"; other
    /// models keep the default). Default: the connected device's IMU, unless a calibration file is set.
    /// setGyroBiasStd wins over both.
    void setImuModel(const std::string& model) {
        properties.imuModel = model;
    }
    /**
     * Reset the Basalt config to the defaults (called by the constructor). They are Basalt's stereo-inertial defaults
     * with the tuned "lux" changes, the config all VIO and SLAM accuracy numbers were measured with:
     *  - optical_flow_type frame_to_frame, 1 point per detection grid cell.
     *  - optical_flow_detection_grid_size -1 = 1/16 of the image width, at least 40 px: the number of features does
     *    not grow with the resolution. A size set in a loaded config is used as given, in pixels.
     *  - optical_flow_image_safe_radius -1 = half the image width, at least 320 px: drops features in the image corners,
     *    where wide lenses distort most. A radius set in a loaded config is used as given, in pixels.
     *  - vio_use_lm and mapper_use_lm false (Gauss-Newton, as in the tuned config).
     *  - vio_zupt_enable true: zero-velocity update while the camera is still. Static drift drops from 1-20 m/min
     *    (RVC2 diverges) to under 1 mm/min, with no ATE change on moving data.
     *  - optical_flow_detection_retry_frames -1 = platform default: 1 on the host (re-detect in empty cells every
     *    frame), 8 on the device (fits 60 FPS in about one RVC4 core). A value set in a loaded config is kept.
     */
    void setDefaultVIOConfig();
    /// Run the internal stereo Sync on the host (needed when left/right come from host input queues).
    void runSyncOnHost(bool runOnHost);

   protected:
    CalibrationHandler readCalibration();
    virtual std::string readImuModel();  ///< host: Device::getConnectedIMU(); the firmware asks the IMU driver

   private:
    class Impl;
    Pimpl<Impl> pimpl;

    void run() override;
    void initialize(std::vector<std::shared_ptr<ImgFrame>> frames);
    void addCallbacks();
    void stereoCB(std::shared_ptr<ADatatype> in);
    void imuCB(std::shared_ptr<ADatatype> imuData);
    void stop() override;
    Input inSync{*this, {"inSync", DEFAULT_GROUP, false, 0, {{DatatypeEnum::MessageGroup, true}}}};
    bool initialized = false;
    bool initFailed = false;  ///< initialize() threw: the error is logged and the pipeline stops
};
}  // namespace node
}  // namespace dai
