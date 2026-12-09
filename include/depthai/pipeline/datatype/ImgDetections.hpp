#pragma once

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/common/Keypoint.hpp"
#include "depthai/common/Point2f.hpp"
#include "depthai/common/RotatedRect.hpp"
#include "depthai/common/optional.hpp"
#include "depthai/config/config.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/ImgDetectionsT.hpp"
#include "depthai/pipeline/datatype/Transformable.hpp"
#include "depthai/utility/ProtoSerializable.hpp"

#ifdef DEPTHAI_XTENSOR_SUPPORT
    #include <xtensor/containers/xadapt.hpp>
    #include <xtensor/containers/xbuffer_adaptor.hpp>
    #include <xtensor/core/xlayout.hpp>
    #include <xtensor/core/xmath.hpp>
    #include <xtensor/core/xtensor_forward.hpp>
#endif

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/core/mat.hpp>
    #include <opencv2/opencv.hpp>
#endif

namespace dai {

struct ImgDetection {
    uint32_t label = 0;
    std::string labelName;
    float confidence = 0.f;
    /// Legacy outer bounds of the detection, in the units of boundingBox. All four 0 means "not set".
    float xmin = 0.f;
    float ymin = 0.f;
    float xmax = 0.f;
    float ymax = 0.f;
    std::optional<RotatedRect> boundingBox;
    std::optional<KeypointsList> keypoints;

    ImgDetection() = default;
    ImgDetection(const RotatedRect& boundingBox, float confidence = 0.f, uint32_t label = 0);
    ImgDetection(const RotatedRect& boundingBox, std::string labelName, float confidence = 0.f, uint32_t label = 0);
    ImgDetection(const RotatedRect& boundingBox, const KeypointsList& keypoints, float confidence = 0.f, uint32_t label = 0);
    ImgDetection(const RotatedRect& boundingBox, const KeypointsList& keypoints, std::string labelName, float confidence = 0.f, uint32_t label = 0);

    /**
     * Sets the bounding box and the legacy coordinates of the detection.
     * @note For a normalized bounding box, the legacy coordinates are correct only when the angle is 0 or 180 degrees, or the frame
     * is square. Use setBoundingBox(boundingBox, width, height) when the frame size is known.
     */
    void setBoundingBox(RotatedRect boundingBox);

    /**
     * Sets the bounding box and the legacy coordinates of the detection.
     * The legacy coordinates are the outer rectangle in a frame of the given size (see RotatedRect::getOuterRectInFrame()).
     * @param boundingBox Bounding box of the detection
     * @param width Width of the frame in pixels
     * @param height Height of the frame in pixels
     */
    void setBoundingBox(RotatedRect boundingBox, unsigned int width, unsigned int height);

    /**
     * Returns the bounding box if it was set, else it constructs an axis-aligned one from the legacy xmin, ymin, xmax, ymax values.
     * The legacy values are normalized when all of them are 1 or less, else they are in pixels.
     * @throws std::runtime_error if the bounding box is not set and all legacy values are 0
     */
    RotatedRect getBoundingBox() const;

    /**
     * Sets the bounding box and the legacy coordinates of the detection from the top-left and bottom-right points.
     */
    void setOuterBoundingBox(const float xmin, const float ymin, const float xmax, const float ymax);

    /**
     * Returns the outer bounding box as [minx, miny, maxx, maxy].
     * Returns the legacy xmin, ymin, xmax, ymax values when they are set (not all 0), else the outer rectangle of the bounding box.
     * @throws std::runtime_error if all legacy values are 0 and the bounding box is not set
     */
    std::array<float, 4> getOuterBoundingBox() const;

    /**
     * Sets the keypoints of the detection.
     * @param keypoints list of Keypoint objects to set.
     * @note This will clear any existing keypoints and edges.
     */
    void setKeypoints(const KeypointsList keypoints);

    /**
     * Sets the keypoints of the detection.
     * @param keypoints list of Keypoint objects to set.
     * @note This will clear any existing keypoints and edges.
     */
    void setKeypoints(const std::vector<Keypoint> keypoints);

    /**
     * Sets the keypoints of the detection.
     * @param keypoints list of Point2f objects to set.
     * @note This will clear any existing keypoints and edges.
     */
    void setKeypoints(const std::vector<Keypoint> keypoints, const std::vector<Edge> edges);

    /**
     * Sets the keypoints of the detection.
     * @param keypoints list of Point3f objects to set.
     * @note This will clear any existing keypoints and edges.
     */
    void setKeypoints(const std::vector<Point3f> keypoints);

    /**
     * Sets the keypoints of the detection.
     * @param keypoints list of Point2f objects to set.
     * @note This will clear any existing keypoints and edges.
     */
    void setKeypoints(const std::vector<Point2f> keypoints);

    /**
     * Returns a list of Keypoint objects, or empty list if no keypoints were set.
     */
    std::vector<Keypoint> getKeypoints() const;

    /**
     * Returns a list of Point2f coordinates of the keypoints, or empty list if no keypoints were set.
     */
    std::vector<Point2f> getKeypoints2f() const;

    /**
     * Returns a list of Point3f coordinates of the keypoints, or empty list if no keypoints were set.
     */
    std::vector<Point3f> getKeypoints3f() const;

    /**
     * Sets edges for the keypoints, throws if no keypoints were set beforehand.
     */
    void setEdges(const std::vector<Edge> edges);

    /**
     * Returns a list of edges, each edge is a pair of indices, or empty list if no keypoints were set.
     */
    std::vector<Edge> getEdges() const;

    /**
     * Returns the X coordinate of the center of the bounding box.
     */
    float getCenterX() const;

    /**
     * Returns the Y coordinate of the center of the bounding box.
     */
    float getCenterY() const;

    /**
     * Returns the width of the (rotated) bounding box.
     */
    float getWidth() const;

    /**
     * Returns the height of the (rotated) bounding box.
     */
    float getHeight() const;

    /**
     * Returns the angle of the bounding box.
     */
    float getAngle() const;

    /**
     * Transforms the detection from the source ImgTransformation to the target ImgTransformation.
     * @param source Source image transformation.
     * @param target Target image transformation.
     */
    void transform(const ImgTransformation& source, const ImgTransformation& target);

    DEPTHAI_SERIALIZE_DECL(ImgDetection, label, labelName, confidence, xmin, ymin, xmax, ymax, boundingBox, keypoints);
};

/**
 * ImgDetections message. Carries normalized detections and optional segmentation mask.
 * The segmentation mask is stored as a single-channel INT8 2-d array, where the value represents the instance index in the list of detections.
 * The value 255 is treated as a background pixel (no instance).
 */
class ImgDetections : public ImgDetectionsT<ImgDetection>, public ProtoSerializable, public TransformableCRTP<ImgDetections> {
   protected:
    /**
     * Internal transform hook used by transformTo() to apply ImgDetections-specific transformation logic.
     */
    void transformToInternal(const ImgTransformation& target) override;

   public:
    ~ImgDetections() override;
    friend class TransformableCRTP<ImgDetections>;

    using Base = ImgDetectionsT<dai::ImgDetection>;
    using Base::Base;
    using Base::detections;
    using Base::segmentationMaskHeight;
    using Base::segmentationMaskWidth;
    using Base::sequenceNum;
    using Base::ts;
    using Base::tsDevice;
    using Base::tsSystem;
    using Transformable::transformation;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;
    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::ImgDetections;
    }

    /**
     * Returns a new ImgDetections message with the detections transformed into the target image transformation.
     *
     * If the target transformation has a different source coordinate system (eg. different camera socket) than the one the detections were originally generated
     * in, the remapping will be inaccurate due to the lack of depth information.
     *
     * The segmentation mask is not transformed. Use Align node to transform the segmentation mask to the target transformation if needed.
     *
     * @param target Target image transformation.
     */
    ImgDetections transformTo(const ImgTransformation& target) const;

#ifdef DEPTHAI_ENABLE_PROTOBUF
    /**
     * Serialize message to proto buffer
     *
     * @returns serialized message
     */
    std::vector<std::uint8_t> serializeProto(bool = false) const override;

    /**
     * @brief Set from a deserialized protobuf message of this object
     */
    void deserializeProto(const std::vector<std::uint8_t>& bytes) override;

    /**
     * Serialize schema to proto buffer
     *
     * @returns serialized schema
     */
    ProtoSerializable::SchemaPair serializeSchema() const override;
#endif
    DEPTHAI_SERIALIZE_DECL(ImgDetections, sequenceNum, ts, tsDevice, tsSystem, detections, transformation, segmentationMaskWidth, segmentationMaskHeight);
};

}  // namespace dai
