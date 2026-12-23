#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "depthai/pipeline/datatype/TransformData.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

/**
 * Configuration of an OkvisSLAM node. Every setter writes here.
 */
struct OkvisSLAMProperties : PropertiesSerializable<Properties, OkvisSLAMProperties> {
    std::string configPath;
    std::string vocabularyDir;
    std::optional<bool> doLoopClosures;
    std::optional<bool> doFinalBa;
    std::optional<bool> enforceRealtime;
    std::optional<bool> onlineExtrinsics;
    bool blocking = false;
    std::int32_t numThreads = 0;
    std::int32_t maxKeypoints = 0;
    double detectionThreshold = 0.0;
    double absoluteThreshold = 0.0;
    std::int32_t numKeyframes = 0;
    bool publishMapPoints = false;
    bool useImuCalibration = false;
    bool useSpecTranslation = true;
    std::int64_t imuTimeOffsetNs = 0;
    std::optional<Transform> imuExtrinsics;
    std::optional<Transform> localTransform;

    ~OkvisSLAMProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(OkvisSLAMProperties,
                           configPath,
                           vocabularyDir,
                           doLoopClosures,
                           doFinalBa,
                           enforceRealtime,
                           onlineExtrinsics,
                           blocking,
                           numThreads,
                           maxKeypoints,
                           detectionThreshold,
                           absoluteThreshold,
                           numKeyframes,
                           publishMapPoints,
                           useImuCalibration,
                           useSpecTranslation,
                           imuTimeOffsetNs,
                           imuExtrinsics,
                           localTransform);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::OkvisSLAMProperties>;
