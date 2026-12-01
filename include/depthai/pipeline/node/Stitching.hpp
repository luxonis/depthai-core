#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/pipeline/DeviceNode.hpp"
#include "depthai/pipeline/Subnode.hpp"
#include "depthai/pipeline/node/Sync.hpp"
#include "depthai/properties/StitchingProperties.hpp"

namespace dai {
namespace node {

/**
 * @brief Stitching node. Combines N time-synced image streams into a single stitched image.
 *
 * The node runs on the host by default and can run on an RVC4 device when selected with `setRunOnHost(false)`; RVC2
 * cannot run it on-device, so there it falls back to the host. Host execution requires depthai-core OpenCV support.
 * Inputs are fixed at build() time and synced by an internal Sync subnode that follows the node's execution side, so
 * host-mode sources may come from different devices. Two independent stitching modes are available:
 *
 *  - `Mode::PANORAMA` composes a panorama of the calibrated, undistorted inputs from their intrinsics and rotations
 *    by default. With `setUseInputCalibration(false)` it wraps OpenCV's cv::Stitcher instead and registers the images
 *    from their content, so no calibration is needed, but the cameras have to overlap.
 *  - `Mode::PLANAR_PROJECTION` projects the images onto a plane given in the common origin frame of the inputs
 *    (bird's-eye view), driven purely by the calibration carried in the messages, so it also works without overlap.
 *    All input transformations must have the same origin camera socket.
 *
 * The stitched frame carries an ImgTransformation describing the virtual camera that rendered it, so that the image can
 * be placed in space, e.g. wrapped onto a cylinder next to a point cloud. In `Mode::PLANAR_PROJECTION` that is the
 * pinhole view of `setView()`, relative to the common origin of the inputs. In `Mode::PANORAMA` the camera model follows
 * `setCameraModel()`: dai::CameraModel::Perspective, Cylindrical or Equirectangular (see dai::CameraModel for their
 * projection formulas), the focal length is the radius of the projection surface in pixels and the principal point is the
 * pixel the panorama Z axis projects to. A dai::CameraModel names a projection surface together with a distortion model;
 * the panorama is rendered straight onto its surface, so the output never carries distortion coefficients and
 * getDistortionModel() on it reports the surface, not a lens. See src/pipeline/utilities/Stitching/README.md for the details.
 * A panorama composed from the input calibration is expressed in the destination
 * coordinate system of the inputs, centered at the mean of their camera centers. A visually registered panorama is only
 * known relative to its inputs, so it is expressed through the first contributing input: in the destination coordinate
 * system of that input's extrinsics when it carries some, and relative to that input's camera, with an AUTO socket,
 * otherwise.
 */
class Stitching : public DeviceNodeCRTP<DeviceNode, Stitching, StitchingProperties>, public HostRunnable {
   public:
    constexpr static const char* NAME = "Stitching";

    /**
     * Stitching mode.
     */
    using Mode = StitchingProperties::Mode;

    /**
     * A plane the images are projected onto in `Mode::PLANAR_PROJECTION`, expressed in the common origin frame of the
     * input transformations.
     */
    using Plane = StitchingProperties::Plane;

    /**
     * The pinhole camera `Mode::PLANAR_PROJECTION` renders the plane from.
     */
    using VirtualCamera = StitchingProperties::VirtualCamera;

    /**
     * Seam estimation method.
     */
    using SeamFinder = StitchingProperties::SeamFinder;

   protected:
    using DeviceNodeCRTP::DeviceNodeCRTP;

   public:
    Stitching();
    Stitching(std::unique_ptr<Properties> props);
    ~Stitching() override;

    /**
     * Internal Sync node time-aligning the inputs.
     */
    Subnode<dai::node::Sync> sync{*this, "sync"};

   private:
    // Configure-mode nodes do not instantiate subnodes, so retain their deserialized dynamic input interface locally.
    std::unique_ptr<InputMap> configuredInputs =
        configureMode ? std::make_unique<InputMap>(
                            *this, "inputs", InputDescription{"", DEFAULT_GROUP, false, 10, {{{DatatypeEnum::Buffer, true}}}, DEFAULT_WAIT_FOR_MESSAGE})
                      : nullptr;

   public:
    /**
     * A map of inputs, one per stitched source. Populated by build().
     */
    InputMap& inputs = configuredInputs ? *configuredInputs : sync->inputs;

    /**
     * Stitched image, ImgFrame of type BGR888i. Its transformation describes the virtual camera that rendered it, see the
     * class documentation.
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};
    /**
     * Optional GRAY8 visibility masks, keyed input0..inputN-1 in source order, with the panorama transformation.
     * Nonzero pixels identify each source's seam region, or the pixels retained after direct copying in input order.
     * Linked outputs emit once when the composition is prepared, and again after it is reset. Available on the host
     * in PANORAMA mode with input calibration. Link to ImgDetectionsFilter.inputSourceMasks using the detection key
     * for the corresponding camera. Blending can mix sources near seams beyond these regions.
     */
    OutputMap outSourceMasks{*this, "outSourceMasks", {DEFAULT_NAME, DEFAULT_GROUP, {{{DatatypeEnum::ImgFrame, false}}}}};

    /**
     * Build the node with a fixed set of sources. The number of inputs cannot change afterwards.
     * @param sources Outputs to stitch, at least two. Inputs are named input0..inputN-1 in this order
     */
    std::shared_ptr<Stitching> build(const std::vector<Node::Output*>& sources);

    /**
     * Build the node with a fixed number of unlinked inputs, to be fed from host queues.
     * @param numInputs Number of inputs to stitch, at least two. Inputs are named input0..inputN-1
     */
    std::shared_ptr<Stitching> build(size_t numInputs);

    /**
     * Number of inputs the node was built with.
     */
    size_t getNumInputs() const;

    /**
     * Set the maximal interval between messages of a synced group.
     * @param syncThreshold Maximal interval between messages in the group
     */
    void setSyncThreshold(std::chrono::nanoseconds syncThreshold);

    /**
     * Specify whether to run on host or an RVC4 device. By default, the node runs on host.
     */
    void setRunOnHost(bool runOnHost);

    /**
     * Check whether the node is configured to run on host.
     */
    bool runOnHost() const override;

    /**
     * Set the stitching mode. `Mode::PLANAR_PROJECTION` additionally needs a plane, see `setPlane()`.
     */
    void setMode(Mode mode);
    Mode getMode() const;

    /**
     * Plane the images are projected onto, in `Mode::PLANAR_PROJECTION`. Required in that mode.
     *
     * The plane is expressed in the common origin frame of the incoming transformations, which is the camera socket
     * their extrinsics are relative to. A plane that all cameras look at from the same side gives the usual bird's-eye
     * view; the plane does not have to be horizontal.
     *
     * In `Mode::PANORAMA` with `setUseInputCalibration(true)`, the plane is the ground: the panorama is levelled with it
     * and projected onto it out to `setMaxRange()` from the mean camera center, and onto a vertical wall beyond. The
     * camera positions are then used, so that what lies on the ground lines up across cameras mounted apart. Every camera
     * must be on the same side of the plane. Without a plane, the panorama treats the cameras as sharing one center and
     * everything as far away.
     */
    void setPlane(const Plane& plane);
    void setPlane(const Point3f& point, const Point3f& normal, LengthUnit unit = LengthUnit::CENTIMETER);
    std::optional<Plane> getPlane() const;

    /**
     * Camera the plane is rendered from, in `Mode::PLANAR_PROJECTION`.
     *
     * By default the view is computed from the content: the node intersects the field of view of every input with the
     * plane and places a camera looking straight at the plane so that all of the footprints fit, at a resolution
     * derived from the inputs and bounded by `setMaxViewSize()`.
     */
    void setView(const VirtualCamera& view);
    void setViewAuto();
    std::optional<VirtualCamera> getView() const;

    /**
     * Upper bound on the size of the automatically computed view, in pixels. Defaults to 1920x1920.
     */
    void setMaxViewSize(uint32_t width, uint32_t height);

    /**
     * Distance from a camera center beyond which the plane is not painted anymore. Bounds the automatic view and cuts
     * off the region around the horizon, where a few pixels are stretched over a large part of the plane. Defaults to
     * 10 meters.
     *
     * In a panorama projected onto the ground (see `setPlane()`), it is the distance to the wall instead. Everything that
     * does not lie on the ground is treated as standing at that distance, so set it to the typical distance of the
     * background, not to the extent of the ground: what is farther than the wall is doubled at the seams by about the
     * camera spacing divided by the wall distance, in radians. With cameras 70 cm apart, the 10 meter default misplaces
     * a distant background by 4 degrees, which is worse than not setting a plane; a wall at 60 meters keeps it within 0.7.
     */
    void setMaxRange(float range, LengthUnit unit = LengthUnit::CENTIMETER);
    float getMaxRange(LengthUnit unit = LengthUnit::CENTIMETER) const;

    /**
     * Smallest angle between a camera ray and the plane for the ray to still be used. Rays hitting the plane at a
     * shallower angle are heavily stretched, so they are dropped. Defaults to 5 degrees.
     */
    void setMinIncidenceAngle(float degrees);
    float getMinIncidenceAngle() const;

    /**
     * Set the projection surface the images are warped onto. Defaults to Equirectangular (a sphere).
     * Only used in `Mode::PANORAMA`.
     *
     * The value picks the surface of the output, not a lens: Equirectangular renders onto a sphere, Cylindrical onto a
     * cylinder and Perspective onto a pinhole plane, all without distortion. Fisheye and RadialDivision are distortion
     * models of the pinhole plane rather than surfaces to render onto, so they are rejected. The input images may carry
     * any pinhole model; with `setUseInputCalibration(true)` they must be undistorted.
     * @param model dai::CameraModel::Equirectangular, Cylindrical or Perspective
     * @throws std::invalid_argument for any other model
     */
    void setCameraModel(CameraModel model);
    CameraModel getCameraModel() const;

    /**
     * Use the intrinsics and rotations carried by the input ImgTransformations to compose a panorama. Enabled by
     * default; `false` registers the images visually with OpenCV's cv::Stitcher instead, see `setContinuous()` and
     * `setEstimationFrames()`.
     *
     * All inputs must be expressed relative to exactly the same destination device ID and camera socket. Translation
     * is ignored, so all camera centers are treated as coincident. Cylindrical panoramas use the normalized mean input
     * camera Y axis as the cylinder axis. When enabled, panorama composition starts from the first synchronized group
     * without feature matching or bundle adjustment. With `SeamFinder::NONE`, warped inputs are copied in order and
     * later inputs replace earlier ones in overlapping regions. Other seam finders enable seam estimation, exposure
     * compensation, and blending. The prepared composition is reused for subsequent groups, while the exposure gains keep
     * following the overlaps of the incoming groups. Only undistorted
     * inputs are accepted. Only used in `Mode::PANORAMA`.
     */
    void setUseInputCalibration(bool useInputCalibration);

    /**
     * Return whether panorama composition uses the calibration carried by the input ImgTransformations.
     */
    bool getUseInputCalibration() const;

    /**
     * Re-estimate the camera parameters on every frame. Only used in `Mode::PANORAMA`.
     *
     * When true, registration runs for every synced group, which is slow but tolerates cameras that
     * move relative to each other. When false, registration evaluates getEstimationFrames() complete
     * candidates without composing them, selects the one with the strongest geometrically consistent feature-match score,
     * and then starts emitting panoramas using that transform. Projection maps, output regions, seam masks and exposure
     * parameters are prepared with the first emitted panorama and reused for subsequent groups.
     */
    void setContinuous(bool continuous);
    bool getContinuous() const;

    /**
     * Number of complete registration candidates evaluated before the strongest transform is fixed.
     * Failed registrations, oversized candidates, and candidates that omit an input do not count. No panorama is emitted
     * while the candidates are being evaluated. Only used when continuous is false.
     */
    void setEstimationFrames(uint32_t frames);
    uint32_t getEstimationFrames() const;

    /**
     * Reject panorama registrations whose projected canvas exceeds this size before it is allocated and composed.
     * This protects against degenerate feature matches producing extremely large canvases. By default the size is
     * unbounded.
     */
    void setMaxPanoramaSize(uint32_t width, uint32_t height);

    /**
     * Discard the fixed transform and composition state and re-run the estimation. In `Mode::PLANAR_PROJECTION` the
     * projection maps, seams and exposure gains are rebuilt from the next synced group. In non-continuous
     * `Mode::PANORAMA`, registration is repeated and the fixed maps, regions, seams and exposure parameters are rebuilt.
     */
    void resetTransform();

    /// Confidence below which an image is dropped from the panorama
    void setPanoConfidenceThreshold(double threshold);
    double getPanoConfidenceThreshold() const;

    /**
     * Set the panorama seam finder. In calibrated panorama mode, `NONE` selects direct composition; other values also
     * enable exposure compensation and blending.
     */
    void setSeamFinder(SeamFinder finder);
    SeamFinder getSeamFinder() const;

    void buildInternal() override;
    /**
     * Falls back to host execution on RVC2, which cannot run the node on-device.
     */
    void buildStage1() override;
    void run() override;

   private:
    void initializeHostState();
    void invalidateHostState();
    void initializeInputNames(size_t numInputs);

    class Impl;
    std::shared_ptr<Impl> impl;
    std::atomic_bool hostStateInvalidated{false};
    mutable std::mutex hostPropertiesMutex;

    Input inSync{*this, {"inSync", DEFAULT_GROUP, false, 4, {{DatatypeEnum::MessageGroup, true}}}};
    std::vector<std::string> inputNames;
    bool runOnHostVar = true;
};

}  // namespace node
}  // namespace dai
