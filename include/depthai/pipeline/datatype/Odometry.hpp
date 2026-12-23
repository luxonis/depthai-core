#pragma once

#include "depthai/common/Point3d.hpp"
#include "depthai/pipeline/datatype/TransformData.hpp"

namespace dai {

/**
 * Odometry message: pose, velocity and tracking health of the tracked body.
 *
 * Pose (inherited from TransformData): the body frame expressed in the reference frame (see OkvisSLAM.hpp).
 * NO COVARIANCE: the message carries no uncertainty. The estimator's covariance is not statistically consistent yet,
 * so none is published. Do not derive one from status.
 * Legacy firmware can forward the pose and linear velocity. Re-encoding on legacy firmware also resets the tracking fields to their defaults.
 */
class Odometry : public TransformData {
   public:
    /// Health of the odometry (tracker). Producers that do not report it leave OK.
    enum class TrackingStatus : std::uint8_t {
        OK,        ///< Pose is tracked with image features.
        DEGRADED,  ///< Pose is valid but drifts fast, e.g. too few tracked features (IMU-driven).
        LOST,      ///< Pose not tracked; the producer holds its last good pose and velocity is 0.
    };
    /// Relation of the pose to a map. Set by SLAM nodes; odometry-only producers leave NONE.
    enum class MapStatus : std::uint8_t {
        NONE,       ///< The producer has no map. The pose is in the odom frame.
        SEARCHING,  ///< A map exists, but this session is not linked to it yet. The pose is not in the map's frame.
        LOCALIZED,  ///< The pose is in the map frame.
    };
    using Buffer::sequenceNum;
    using Buffer::ts;
    using Buffer::tsDevice;
    using Buffer::tsSystem;
    using TransformData::transform;

    /**
     * Construct an Odometry message with an identity pose and zero velocity.
     */
    Odometry();

    /**
     * Construct an Odometry message.
     * @param transform Pose of the tracked body.
     * @param velocity Linear velocity in the pose reference coordinate system, in m/s.
     */
    Odometry(const Transform& transform, const Point3d& velocity);

    /**
     * Construct an Odometry message from translation, quaternion, and velocity.
     * @param x Translation along the x axis, in meters.
     * @param y Translation along the y axis, in meters.
     * @param z Translation along the z axis, in meters.
     * @param qx Quaternion x component.
     * @param qy Quaternion y component.
     * @param qz Quaternion z component.
     * @param qw Quaternion w component.
     * @param velocity Linear velocity in the pose reference coordinate system, in m/s.
     */
    Odometry(double x, double y, double z, double qx, double qy, double qz, double qw, const Point3d& velocity);

    ~Odometry() override;

    /// Linear velocity of the body, in the REFERENCE frame (same axes as the translation), m/s.
    Point3d velocity;
    /// Angular velocity of the body, in the BODY frame, rad/s (gyro minus estimated bias). Zero when not reported.
    Point3d angularVelocity;
    TrackingStatus status = TrackingStatus::OK;
    MapStatus mapStatus = MapStatus::NONE;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::Odometry;
    }

    DEPTHAI_SERIALIZE_DECL(Odometry, sequenceNum, ts, tsDevice, tsSystem, transform, velocity);

   private:
    friend class StreamMessageParser;
    void deserializeMetadata(const std::uint8_t* metadata, std::size_t size);
};

}  // namespace dai
