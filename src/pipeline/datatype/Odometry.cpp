#include "depthai/pipeline/datatype/Odometry.hpp"

#include <tuple>

namespace dai {

using OdometryTrackingMetadata = std::tuple<Point3d, Odometry::TrackingStatus, Odometry::MapStatus>;

Odometry::Odometry() : TransformData(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0) {}

Odometry::Odometry(const Transform& transform, const Point3d& velocity) : TransformData(transform), velocity(velocity) {}

Odometry::Odometry(double x, double y, double z, double qx, double qy, double qz, double qw, const Point3d& velocity)
    : TransformData(x, y, z, qx, qy, qz, qw), velocity(velocity) {}

Odometry::~Odometry() = default;

void Odometry::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata.clear();
    nop::Serializer<utility::VectorWriter> serializer{std::move(metadata)};
    auto result = serializer.Write(*this);
    if(result && (angularVelocity.x != 0 || angularVelocity.y != 0 || angularVelocity.z != 0 || status != TrackingStatus::OK || mapStatus != MapStatus::NONE)) {
        result = serializer.Write(OdometryTrackingMetadata{angularVelocity, status, mapStatus});  // Older decoders read only the original structure.
    }
    if(!result) throw std::runtime_error(result.GetErrorMessage());
    metadata = std::move(serializer.writer().take());
    datatype = DatatypeEnum::Odometry;
}

void Odometry::deserializeMetadata(const std::uint8_t* metadata, std::size_t size) {
    nop::Deserializer<nop::BufferReader> deserializer{metadata, size};
    auto result = deserializer.Read(this);
    if(!result) throw std::runtime_error(result.GetErrorMessage());
    if(!deserializer.reader().empty()) {
        OdometryTrackingMetadata tracking{};
        result = deserializer.Read(&tracking);
        if(!result) throw std::runtime_error(result.GetErrorMessage());
        std::tie(angularVelocity, status, mapStatus) = tracking;
    }
}

}  // namespace dai
