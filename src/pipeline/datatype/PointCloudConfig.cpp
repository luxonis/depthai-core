#include "depthai/pipeline/datatype/PointCloudConfig.hpp"

#include <cmath>
#include <stdexcept>

#ifndef RVC2_FW
    #include "utility/Logging.hpp"
#endif

namespace dai {

PointCloudConfig::~PointCloudConfig() = default;

void PointCloudConfig::serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const {
    metadata = utility::serialize(*this);
    datatype = DatatypeEnum::PointCloudConfig;
}

PointCloudConfig& PointCloudConfig::setMinDistance(float value) {
    if(!std::isfinite(value) || value < 0) throw std::invalid_argument("PointCloud minDistance must be finite and nonnegative");
    minDistance = value;
    return *this;
}

float PointCloudConfig::getMinDistance() const {
    return minDistance;
}

PointCloudConfig& PointCloudConfig::setMaxDistance(float value) {
    if(!std::isfinite(value) || value < 0) throw std::invalid_argument("PointCloud maxDistance must be finite and nonnegative");
    maxDistance = value;
    return *this;
}

float PointCloudConfig::getMaxDistance() const {
    return maxDistance;
}

PointCloudConfig& PointCloudConfig::setVoxelSize(float value) {
    if(!std::isfinite(value) || value < 0) throw std::invalid_argument("PointCloud voxelSize must be finite and nonnegative");
    voxelSize = value;
    return *this;
}

float PointCloudConfig::getVoxelSize() const {
    return voxelSize;
}

bool PointCloudConfig::getOrganized() const {
    return organized;
}

std::array<std::array<float, 4>, 4> PointCloudConfig::getTransformationMatrix() const {
    return transformationMatrix;
}

LengthUnit PointCloudConfig::getLengthUnit() const {
    return lengthUnit;
}

PointCloudConfig& PointCloudConfig::setOrganized(bool enable) {
    organized = enable;
    return *this;
}

PointCloudConfig& PointCloudConfig::setTransformationMatrix(const std::array<std::array<float, 4>, 4>& mat) {
    transformationMatrix = mat;
    return *this;
}

PointCloudConfig& PointCloudConfig::setTransformationMatrix(const std::array<std::array<float, 3>, 3>& mat) {
    const std::array<std::array<float, 4>, 4> m4 = {
        {{mat[0][0], mat[0][1], mat[0][2], 0.f}, {mat[1][0], mat[1][1], mat[1][2], 0.f}, {mat[2][0], mat[2][1], mat[2][2], 0.f}, {0.f, 0.f, 0.f, 1.f}}};
    return setTransformationMatrix(m4);
}

PointCloudConfig& PointCloudConfig::setLengthUnit(LengthUnit unit) {
    lengthUnit = unit;
    return *this;
}

PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(CameraBoardSocket targetCamera) {
    return setTargetCoordinateSystem(std::string{}, targetCamera);
}

PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(HousingCoordinateSystem housingCS) {
    return setTargetCoordinateSystem(std::string{}, housingCS);
}

PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(const std::string& deviceId, CameraBoardSocket targetCamera) {
    coordSystemType = CoordinateSystemType::CAMERA_SOCKET;
    targetCameraSocket = targetCamera;
    targetDeviceId = deviceId;
    return *this;
}

PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(const std::string& deviceId, HousingCoordinateSystem housingCS) {
    coordSystemType = CoordinateSystemType::HOUSING;
    targetHousingCS = housingCS;
    targetDeviceId = deviceId;
    return *this;
}

#include <cmath>
#include <stdexcept>

#ifndef RVC2_FW
PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(CameraBoardSocket targetCamera, bool useSpec) {
    logger::warn(
        "PointCloudConfig::setTargetCoordinateSystem(CameraBoardSocket, bool) is deprecated. "
        "Use PointCloudConfig::setTargetCoordinateSystem(CameraBoardSocket) instead.");
    coordSystemType = CoordinateSystemType::CAMERA_SOCKET;
    targetCameraSocket = targetCamera;
    targetDeviceId.clear();
    useSpecTranslation = useSpec;
    return *this;
}

PointCloudConfig& PointCloudConfig::setTargetCoordinateSystem(HousingCoordinateSystem housingCS, bool useSpec) {
    logger::warn(
        "PointCloudConfig::setTargetCoordinateSystem(HousingCoordinateSystem, bool) is deprecated. "
        "Use PointCloudConfig::setTargetCoordinateSystem(HousingCoordinateSystem) instead.");
    coordSystemType = CoordinateSystemType::HOUSING;
    targetHousingCS = housingCS;
    targetDeviceId.clear();
    useSpecTranslation = useSpec;
    return *this;
}
#endif

PointCloudConfig::CoordinateSystemType PointCloudConfig::getCoordinateSystemType() const {
    return coordSystemType;
}

CameraBoardSocket PointCloudConfig::getTargetCameraSocket() const {
    return targetCameraSocket;
}

HousingCoordinateSystem PointCloudConfig::getTargetHousingCS() const {
    return targetHousingCS;
}

bool PointCloudConfig::getUseSpecTranslation() const {
    return useSpecTranslation;
}

std::string PointCloudConfig::getTargetDeviceId() const {
    return targetDeviceId;
}

}  // namespace dai
