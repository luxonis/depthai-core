#pragma once

#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MapData.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/datatype/TrackedFeatures.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai/utility/Pimpl.hpp"

namespace dai {
namespace node {

/**
 * @brief SLAM on odometry, a rectified image and depth (RTAB-Map). Runs on the host.
 *
 * Frames (REP-105): map is fixed to the world and may jump when a loop closes; odom and body are those of the
 * odometry input. odomCorrection = map -> odom. transform = map -> body = odomCorrection * odom input.
 * For a map pose at IMU rate, multiply the latest odomCorrection with BasaltVIO::imuOdom.
 *
 * Map file: setDatabasePath names it. If the file exists it is loaded at start and mapping continues in it.
 * Save with setSaveDatabaseOnClose, setSaveDatabasePeriodically or saveDatabase().
 *
 * transform.mapStatus: the reference map is the nodes in the database after start, or after the last
 * triggerNewMap(). Without one (new map) LOCALIZED from the first processed keyframe; with one SEARCHING until
 * RTAB-Map accepts the first loop-closure or proximity link to it, then LOCALIZED for good.
 */
class RTABMapSLAM : public dai::NodeCRTP<dai::node::ThreadedHostNode, RTABMapSLAM> {
   public:
    constexpr static const char* NAME = "RTABMapSLAM";

    RTABMapSLAM();
    ~RTABMapSLAM() override;
    Subnode<node::Sync> sync{*this, "sync"};
    InputMap& inputs = sync->inputs;
    std::string rectInputName = "rect";
    std::string depthInputName = "depth";
    std::string featuresInputName = "features";

    /**
     * Input rectified image on which SLAM is performed.
     */
    Input& rect = inputs[rectInputName];
    /**
     * Input depth image on which SLAM is performed.
     */
    Input& depth = inputs[depthInputName];
    /**
     * Input tracked features on which SLAM is performed (optional).
     */
    Input features{*this, {featuresInputName, DEFAULT_GROUP, DEFAULT_BLOCKING, 15, {{{DatatypeEnum::TrackedFeatures, true}}}}};
    /**
     * Odometry input: Odometry or TransformData (odom -> body), stamped in the same clock as rect and depth.
     * An image is mapped only with odometry before and after its timestamp. Odometry with status LOST is not used for the map.
     * odom must have z up along gravity, as BasaltVIO's does; otherwise set Mem/UseOdomGravity to false (setParams).
     */
    Input odom{*this, {"odom", DEFAULT_GROUP, DEFAULT_BLOCKING, 15, {{{dai::DatatypeEnum::TransformData, true}}}}};

    /**
     * map -> body, one message per odometry message, same timestamp and sequenceNum. The message is an Odometry:
     * velocity (rotated into map), angularVelocity and status are copied from the input (defaults if the input is a
     * plain TransformData); mapStatus is set by this node. Declared type stays TransformData, so existing links hold.
     */
    Output transform{*this, {"transform", DEFAULT_GROUP, {{{dai::DatatypeEnum::TransformData, true}}}}};
    /**
     * map -> odom, TransformData, one per odometry message. Identity until LOCALIZED.
     */
    Output odomCorrection{*this, {"odomCorrection", DEFAULT_GROUP, {{{dai::DatatypeEnum::TransformData, true}}}}};
    /**
     * Output obstacle point cloud.
     */
    Output obstaclePCL{*this, {"obstaclePCL", DEFAULT_GROUP, {{{dai::DatatypeEnum::PointCloudData, true}}}}};
    /**
     * Output ground point cloud.
     */
    Output groundPCL{*this, {"groundPCL", DEFAULT_GROUP, {{{dai::DatatypeEnum::PointCloudData, true}}}}};
    /**
     * Output occupancy grid map.
     */
    Output occupancyGridMap{*this, {"occupancyGridMap", DEFAULT_GROUP, {{{dai::DatatypeEnum::MapData, true}}}}};

    /**
     * Output passthrough rectified image.
     */
    Output passthroughRect{*this, {"passthroughRect", DEFAULT_GROUP, {{{dai::DatatypeEnum::ImgFrame, true}}}}};
    /**
     * Output passthrough depth image.
     */
    Output passthroughDepth{*this, {"passthroughDepth", DEFAULT_GROUP, {{{dai::DatatypeEnum::ImgFrame, true}}}}};
    /**
     * Output passthrough features.
     */
    Output passthroughFeatures{*this, {"passthroughFeatures", DEFAULT_GROUP, {{{dai::DatatypeEnum::TrackedFeatures, true}}}}};
    /**
     * Output passthrough odometry pose.
     */
    Output passthroughOdom{*this, {"passthroughOdom", DEFAULT_GROUP, {{{dai::DatatypeEnum::TransformData, true}}}}};

    /**
     * Set RTABMap parameters. Each key given replaces that key's value; other keys keep theirs. Node defaults, set for
     * VIO odometry with every processed frame a keyframe: RGBD/LinearUpdate 0, RGBD/AngularUpdate 0,
     * Mem/RehearsalSimilarity 1.0, Vis/MinInliers 15, RGBD/OptimizeMaxError 2.0, Mem/UseOdomGravity true,
     * Optimizer/GravitySigma 0.1. Other keys keep RTAB-Map's defaults; pass RTAB-Map's value to restore one.
     * For the list of all parameters visit
     *
     * https://github.com/introlab/rtabmap/blob/master/corelib/include/rtabmap/core/Parameters.h
     */
    void setParams(const std::map<std::string, std::string>& params);

    /**
     * Set RTABMap database path. Empty by default: the map stays in memory, and save on close writes /tmp/rtabmap.db.
     */
    void setDatabasePath(const std::string& path) {
        databasePath = path;
    }

    /**
     * No effect: a database that exists at the path is always loaded. Kept for source compatibility.
     */
    void setLoadDatabaseOnStart(bool load) {
        loadDatabaseOnStart = load;
    }

    /**
     * Whether to save the database on close. False by default.
     */
    void setSaveDatabaseOnClose(bool save) {
        saveDatabaseOnClose = save;
    }

    /**
     * Write the map to the database path (/tmp/rtabmap.db if unset) now. Thread-safe; returns when the file is written.
     * No-op in localization mode.
     */
    void saveDatabase();
    /**
     * Localization mode: use the loaded map, do not extend or modify it. Default false (mapping).
     * Needs setDatabasePath to an existing map; otherwise the pipeline throws at start.
     * Sets Mem/IncrementalMemory=false and Mem/InitWMWithAllNodes=true; setParams cannot override these two.
     */
    void setLocalizationMode(bool localize) {
        localizationMode = localize;
    }
    /**
     * Whether to save the database periodically. False by default.
     */
    void setSaveDatabasePeriodically(bool save) {
        saveDatabasePeriodically = save;
    }
    /**
     * Set the interval at which the database is saved. 30.0s by default.
     */
    void setSaveDatabasePeriod(double interval) {
        databaseSaveInterval = interval;
    }
    /**
     * Whether to publish the obstacle point cloud. True by default.
     */
    void setPublishObstacleCloud(bool publish);
    /**
     * Whether to publish the ground point cloud. True by default.
     */
    void setPublishGroundCloud(bool publish);
    /**
     * Whether to publish the ground point cloud. True by default.
     */
    void setPublishGrid(bool publish);
    /**
     * Set the frequency at which the node processes data. 2Hz by default.
     */
    void setFreq(float f) {
        freq = f;
    }
    /**
     * Set the alpha scaling factor for the camera model.
     */
    void setAlphaScaling(float alpha) {
        alphaScaling = alpha;
    }
    /**
     * Odometry variance used for the odometry links of the pose graph (linear m^2, angular rad^2).
     * Defaults: linear 1e-4, angular 1e-5, for VIO input; RTAB-Map's own default (1) lets every loop closure override odometry.
     */
    void setOdometryVariance(float linear, float angular) {
        odomLinearVariance = linear;
        odomAngularVariance = angular;
    }
    /**
     * Whether to use input features for SLAM. False by default.
     */
    void setUseFeatures(bool use);
    void setLocalTransform(std::shared_ptr<TransformData> transform);
    std::shared_ptr<TransformData> getLocalTransform();
    /**
     * Trigger a new map.
     */
    void triggerNewMap();

    void buildInternal() override;
    void buildStage1() override;

   private:
    class Impl;
    Pimpl<Impl> pimplRtabmap;
    void run() override;
    Input inSync{*this, {"inSync", DEFAULT_GROUP, DEFAULT_BLOCKING, 15, {{{dai::DatatypeEnum::MessageGroup, true}}}}};
    void syncCB(std::shared_ptr<dai::ADatatype> data);
    void odomPoseCB(std::shared_ptr<dai::ADatatype> data);
    void imuCB(std::shared_ptr<dai::ADatatype> msg);
    void initialize(dai::Pipeline& pipeline, int instanceNum, int width, int height);
    float alphaScaling = -1.0;
    bool useFeatures = false;
    bool initialized = false;
    std::map<std::string, std::string> rtabParams;
    std::string databasePath = "";
    double databaseSaveInterval = 30.0;
    bool loadDatabaseOnStart = false;
    bool saveDatabaseOnClose = false;
    bool saveDatabasePeriodically = false;
    bool localizationMode = false;
    float freq = 2.0f;
    float odomLinearVariance = 1e-4f;
    float odomAngularVariance = 1e-5f;
};

}  // namespace node
}  // namespace dai
