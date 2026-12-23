#pragma once

#include <unordered_map>
#include <vector>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/config/config.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/Transformable.hpp"
#include "depthai/utility/ProtoSerializable.hpp"

#ifdef DEPTHAI_HAVE_PCL_SUPPORT
    #include <pcl/point_cloud.h>
    #include <pcl/point_types.h>
#endif

namespace dai {

/**
 * PointCloudData message. Carries point cloud data.
 */
class PointCloudData : public Buffer, public ProtoSerializable, public TransformableCRTP<PointCloudData> {
   protected:
    /**
     * Internal transform hook used by transformTo() to apply PointCloudData-specific transformation logic.
     *
     * Point cloud remapping is currently not implemented here. Use Align on the source
     * images before generating the point cloud instead.
     */
    void transformToInternal(const ImgTransformation& target) override;

    unsigned int width = 0;    // width in pixels (for organized) or number of points (for unorganized)
    unsigned int height = 0;   // height in pixels (for organized) or 1 (for unorganized)
    uint32_t instanceNum = 0;  // Which source created this frame
    float minx = 0, miny = 0, minz = 0;
    float maxx = 0, maxy = 0, maxz = 0;

    bool color = false;

   public:
    friend class TransformableCRTP<PointCloudData>;
    using Buffer::getSequenceNum;
    using Buffer::getTimestamp;
    using Buffer::getTimestampDevice;
    using Buffer::getTimestampSystem;
    using Buffer::sequenceNum;
    using Buffer::ts;
    using Buffer::tsDevice;
    using Buffer::tsSystem;
    using Transformable::getTransformation;
    using Transformable::setTransformation;
    using Transformable::transformation;

    /**
     * Construct PointCloudData message.
     */
    PointCloudData();
    virtual ~PointCloudData();

    std::vector<Point3f> getPoints() const;
    std::vector<Point3fRGBA> getPointsRGB() const;
    void setPoints(const std::vector<Point3f>& points);
    void setPointsRGB(const std::vector<Point3fRGBA>& points);

    /**
     * Retrieves instance number
     */
    unsigned int getInstanceNum() const;

    /**
     * Retrieves the height in pixels - in case of a sparse point cloud, this represents the hight of the frame which was used to generate the point cloud
     */
    unsigned int getWidth() const;

    /**
     * Retrieves the height in pixels - in case of a sparse point cloud, this represents the hight of the frame which was used to generate the point cloud
     */
    unsigned int getHeight() const;

    /**
     * Retrieves minimal x coordinate in depth units (millimeter by default)
     */
    float getMinX() const;

    /**
     * Retrieves minimal y coordinate in depth units (millimeter by default)
     */
    float getMinY() const;

    /**
     * Retrieves minimal z coordinate in depth units (millimeter by default)
     */
    float getMinZ() const;

    /**
     * Retrieves maximal x coordinate in depth units (millimeter by default)
     */
    float getMaxX() const;

    /**
     * Retrieves maximal y coordinate in depth units (millimeter by default)
     */
    float getMaxY() const;

    /**
     * Retrieves maximal z coordinate in depth units (millimeter by default)
     */
    float getMaxZ() const;

    /**
     * Retrieves whether point cloud is sparse
     * @deprecated Use isOrganized() instead. Sparse means height == 1
     */
    [[deprecated("isSparse is deprecated, use isOrganized() instead (isSparse == !isOrganized())")]]
    bool isSparse() const;

    /**
     * Retrieves whether point cloud is organized (height > 1)
     * Organized point clouds have width x height structure from the original image
     * Sparse point clouds have height == 1 and only contain valid points
     */
    bool isOrganized() const;

    /**
     * Retrieves whether point cloud is color
     */
    bool isColor() const;

    /**
     * Specifies frame width
     *
     * @param width frame width
     */
    PointCloudData& setWidth(unsigned int width);

    /**
     * Specifies frame height
     *
     * @param height frame height
     */
    PointCloudData& setHeight(unsigned int height);

    /**
     * Specifies frame size
     *
     * @param height frame height
     * @param width frame width
     */
    PointCloudData& setSize(unsigned int width, unsigned int height);

    /**
     * Specifies frame size
     *
     * @param size frame size
     */
    PointCloudData& setSize(std::tuple<unsigned int, unsigned int> size);

    /**
     * Specifies minimal x coordinate in depth units (millimeter by default)
     *
     * @param val minimal x coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMinX(float val);

    /**
     * Specifies minimal y coordinate in depth units (millimeter by default)
     *
     * @param val minimal y coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMinY(float val);

    /**
     * Specifies minimal z coordinate in depth units (millimeter by default)
     *
     * @param val minimal z coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMinZ(float val);

    /**
     * Specifies maximal x coordinate in depth units (millimeter by default)
     *
     * @param val maximal x coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMaxX(float val);

    /**
     * Specifies maximal y coordinate in depth units (millimeter by default)
     *
     * @param val maximal y coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMaxY(float val);

    /**
     * Specifies maximal z coordinate in depth units (millimeter by default)
     *
     * @param val maximal z coordinate in depth units (millimeter by default)
     */
    PointCloudData& setMaxZ(float val);

    /**
     * Specifies whether point cloud is sparse
     *
     * @param val whether point cloud is sparse
     * @deprecated This setter is deprecated and will be removed in a future release
     */
    [[deprecated("setSparse is deprecated, width and height are set automatically based on organization")]]
    PointCloudData& setSparse(bool val);

    /**
     * Specifies whether point cloud is color
     *
     * @param val whether point cloud is color
     */
    PointCloudData& setColor(bool val);

    /**
     * Specifies instance number
     *
     * @param instanceNum instance number
     */
    PointCloudData& setInstanceNum(unsigned int instanceNum);

    /**
     * Retrieves image transformation data.
     *
     * For PointCloud output, the distortion model and coefficients describe the source image used
     * to generate the cloud. The 3D points themselves are already compensated for that distortion,
     * so the distortion fields are informational.
     */
    const ImgTransformation& getTransformation() const;

    /**
     * Returns a copy of this point cloud.
     *
     * Due to efficiency reasons, point cloud remapping is currently not implemented. Point clouds
     * should be generated from already aligned source messages instead of being transformed after
     * the fact. Use Align on the source inputs before creating the point cloud.
     *
     * @param target Target image transformation.
     */
    PointCloudData transformTo(const ImgTransformation& target) const;

    /**
     * Specifies image transformation data
     *
     * @param transformation transformation data
     */
    PointCloudData& setTransformation(const ImgTransformation& transformation);

    /**
     * Recomputes the bounding box (min/max X, Y, Z) from the current point data.
     * All stored points are included regardless of their z value.
     * If the cloud is empty, all bounds are set to 0.
     */
    PointCloudData& updateBoundingBox();

#ifdef DEPTHAI_ENABLE_PROTOBUF
    /**
     * Serialize message to proto buffer
     *
     * @returns serialized message
     */
    std::vector<std::uint8_t> serializeProto(bool metadataOnly = false) const override;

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

#ifdef DEPTHAI_HAVE_PCL_SUPPORT
    /**
     * Converts PointCloudData to pcl::PointCloud<pcl::PointXYZ>
     */
    pcl::PointCloud<pcl::PointXYZ>::Ptr getPclData() const;
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr getPclDataRGB() const;
    void setPclData(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud);
    void setPclData(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud);
    void setPclDataRGB(const pcl::PointCloud<pcl::PointXYZRGB>::Ptr& cloud);
#else
    template <typename... T>
    struct dependent_false {
        static constexpr bool value = false;
    };
    template <typename... T>
    void getPclData() const {
        static_assert(dependent_false<T...>::value, "Library not configured with PCL support");
    }
    template <typename... T>
    void setPclData(T...) {
        static_assert(dependent_false<T...>::value, "Library not configured with PCL support");
    }
#endif
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::PointCloudData;
    }

    DEPTHAI_SERIALIZE_DECL(
        PointCloudData, width, height, minx, miny, minz, maxx, maxy, maxz, instanceNum, color, transformation, ts, tsDevice, tsSystem, sequenceNum);
};

}  // namespace dai
