#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

/**
 * Configuration of a BasaltVIO node. Every setter writes here; nothing else is sent to the device.
 */
struct BasaltVIOProperties : PropertiesSerializable<Properties, BasaltVIOProperties> {
    std::int32_t runOnHostMode = 0;  ///< 0 automatic, 1 host, 2 device (as RecordVideoProperties)
    std::string config;              ///< basalt::VioConfig as cereal JSON, the format setConfigPath reads
    std::string calibrationPath;     ///< host only
    std::int32_t imuUpdateRate = 200;
    std::int32_t numThreads = 1;
    std::int64_t imuTimeOffsetNs = 0;
    bool useImuCalibration = true;
    bool useSpecTranslation = true;
    std::optional<Transform> imuExtrinsics, localTransform;
    std::vector<double> accelBias, gyroBias, accelNoiseStd, gyroNoiseStd, accelBiasStd, gyroBiasStd;  ///< empty = unset
    std::string imuModel;

    ~BasaltVIOProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(BasaltVIOProperties,
                           runOnHostMode,
                           config,
                           calibrationPath,
                           imuUpdateRate,
                           numThreads,
                           imuTimeOffsetNs,
                           useImuCalibration,
                           useSpecTranslation,
                           imuExtrinsics,
                           localTransform,
                           accelBias,
                           gyroBias,
                           accelNoiseStd,
                           gyroNoiseStd,
                           accelBiasStd,
                           gyroBiasStd,
                           imuModel);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::BasaltVIOProperties>;
