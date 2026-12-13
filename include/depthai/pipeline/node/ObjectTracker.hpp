#pragma once

#include <depthai/pipeline/DeviceNode.hpp>

#include "depthai/pipeline/datatype/Tracklets.hpp"

// standard
#include <fstream>

// shared
#include <depthai/properties/ObjectTrackerProperties.hpp>

namespace dai {
namespace node {

/**
 * @brief ObjectTracker node. Performs object tracking using Kalman filter and hungarian algorithm.
 */
class ObjectTracker : public DeviceNodeCRTP<DeviceNode, ObjectTracker, ObjectTrackerProperties>, public HostRunnable {
   private:
    bool runOnHostVar = false;

   public:
    constexpr static const char* NAME = "ObjectTracker";
    using DeviceNodeCRTP::DeviceNodeCRTP;

    /**
     * Input ImgFrame message on which tracking will be performed. RGBp, BGRp, NV12, YUV420p types are supported.
     * Default queue is non-blocking with size 4.
     */
    Input inputTrackerFrame{*this, {"inputTrackerFrame", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::ImgFrame, false}}}, true}};

    /**
     * Input ImgFrame message on which object detection was performed.
     * On the host, RVC4 and RVC2NG, leave this input unlinked if every detection message
     * carries a transformation. Otherwise supply the frame that provides the missing transform.
     * With numbered inputs the tracker releases redundant frames and keeps a frame sent ahead
     * for a later detection message.
     * Default queue is non-blocking with size 4.
     */
    Input inputDetectionFrame{*this, {"inputDetectionFrame", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::ImgFrame, false}}}, true}};

    /**
     * Input message with image detection from neural network.
     * Default queue is non-blocking with size 4.
     */
    Input inputDetections{*this, {"inputDetections", DEFAULT_GROUP, false, 4, {{{DatatypeEnum::ImgDetections, true}}}, true}};

    /**
     * Input ObjectTrackerConfig message with ability to modify parameters at runtime.
     * Default queue is non-blocking with size 4.
     */
    Input inputConfig{*this, {"inputConfig", DEFAULT_GROUP, false, 4, {{DatatypeEnum::ObjectTrackerConfig, false}}}, true};

    /**
     * Outputs Tracklets message that carries object tracking results.
     * Each tracklet's srcImgDetection preserves the original input detection and its coordinate representation.
     * The tracked roi is normalized relative to inputTrackerFrame.
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::Tracklets, false}}}}};

    /**
     * Passthrough ImgFrame message on which tracking was performed.
     * Suitable for when input queue is set to non-blocking behavior.
     */
    Output passthroughTrackerFrame{*this, {"passthroughTrackerFrame", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Passthrough ImgFrame message on which object detection was performed.
     * On the host, RVC4 and RVC2NG, only frames used to supply a missing transformation
     * are forwarded here.
     * Suitable for when input queue is set to non-blocking behavior.
     */
    Output passthroughDetectionFrame{*this, {"passthroughDetectionFrame", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Passthrough image detections message from neural network output.
     * Suitable for when input queue is set to non-blocking behavior.
     */
    Output passthroughDetections{*this, {"passthroughDetections", DEFAULT_GROUP, {{{DatatypeEnum::ImgDetections, true}}}}};
    /**
     * Specify tracker threshold.
     * @param threshold Above this threshold the detected objects will be tracked. Default 0, all image detections are tracked.
     */
    void setTrackerThreshold(float threshold);

    /**
     * Specify maximum number of object to track.
     * @param maxObjectsToTrack Maximum number of object to track. Maximum 60 in case of SHORT_TERM_KCF, otherwise 1000.
     */
    void setMaxObjectsToTrack(std::int32_t maxObjectsToTrack);

    /**
     * Specify detection labels to track.
     * @param labels Detection labels to track. Default every label is tracked from image detection network output.
     */
    void setDetectionLabelsToTrack(const std::vector<std::uint32_t>& labels);

    /**
     * Specify tracker type algorithm.
     * @param type Tracker type.
     */
    void setTrackerType(TrackerType type);

    /**
     * Specify tracker ID assignment policy.
     * @param type Tracker ID assignment policy.
     */
    void setTrackerIdAssignmentPolicy(TrackerIdAssignmentPolicy type);

    /**
     * Whether tracker should take into consideration class label for tracking.
     */
    void setTrackingPerClass(bool trackingPerClass);

    /**
     * Set the occlusion ratio threshold. Used to filter out overlapping tracklets.
     * @param theshold Occlusion ratio threshold. Default 0.3.
     */
    void setOcclusionRatioThreshold(float theshold);

    /**
     * Set the tracklet lifespan in number of frames. Number of frames after which a LOST tracklet is removed.
     * @param trackletMaxLifespan Tracklet lifespan in number of frames. Default 120.
     */
    void setTrackletMaxLifespan(uint32_t trackletMaxLifespan);

    /**
     * Set the tracklet birth threshold. Minimum consecutive tracked frames required to consider a tracklet as a new (TRACKED) instance.
     * @param trackletBirthThreshold Tracklet birth threshold. Default 3.
     */
    void setTrackletBirthThreshold(uint32_t trackletBirthThreshold);

    /**
     * Enable or disable spatially-aware association. If disabled, only 2D association is used.
     * @param enabled `true` enables spatially-aware association, `false` uses 2D-only association. Default is false.
     */
    void setSpatialAssociation(bool enabled);

    /**
     * Set spatial association weight in [0,1].
     * @param weight Spatial association weight in [0,1] used to blend 2D and spatial association scores (0 = 2D-only scoring, 1 = spatial-only scoring).
     *               This weight affects candidate scoring only; final acceptance still requires passing the 2D IoU threshold gate. Default is 0.5.
     */
    void setSpatialAssociationWeight(float weight);

    /**
     * Set base 3D gating threshold in meters for spatial association.
     * @param thresholdMeters Base spatial gating distance in meters. Default is 1.5m.
     */
    void setSpatialDistanceThreshold(float thresholdMeters);

    /**
     * Set depth-aware gating scale used for spatial association. Increases gating threshold with increased depth.
     * @param scale Depth-aware gating scale factor. Default is 0.35
     */
    void setSpatialDepthAwareScale(float scale);

    /**
     * Specify whether to run on host or device
     * By default, the node will run on device.
     */
    void setRunOnHost(bool runOnHost);

    /**
     * Check if the node is set to run on host
     */
    bool runOnHost() const override;

    void run() override;
};

}  // namespace node
}  // namespace dai
