#pragma once

#include <cstdint>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraImageOrientation.hpp"
#include "depthai/pipeline/datatype/ToFConfig.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

/**
 * Specify properties for ToF
 */
struct ToFProperties : PropertiesSerializable<Properties, ToFProperties> {
    constexpr static int AUTO = 0;

    /**
     * Initial ToF config
     */
    ToFConfig initialConfig;

    /**
     * Num frames in output pool
     */
    int numFramesPool = 4;

    /**
     * Number of shaves reserved for ToF decoding.
     */
    std::optional<std::int32_t> numShaves;

    /// Warp HW IDs to use for undistortion, if empty, use auto/default
    std::vector<int> warpHwIds;

    /**
     * Undistort depth and auxiliary outputs before publishing them.
     */
    bool enableUndistortion = false;

    /**
     * Which socket will color camera use
     */
    CameraBoardSocket boardSocket = CameraBoardSocket::AUTO;

    /**
     * Which camera name will color camera use
     */
    std::string cameraName = "";

    /**
     * Camera sensor image orientation / pixel readout
     */
    CameraImageOrientation imageOrientation = CameraImageOrientation::AUTO;

    /**
     * Camera sensor FPS
     */
    float fps = AUTO;

    /**
     * Pool sizes
     */
    int numFramesPoolRaw = 3;

    /**
     * Modulation frequencies of the ToF sensor in Hz, one for each sensor context (1 to 3). Empty: the default
     * frequencies of the sensor.
     */
    std::vector<std::uint32_t> modulationFrequenciesHz;

    ~ToFProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(ToFProperties,
                           initialConfig,
                           numFramesPool,
                           numShaves,
                           warpHwIds,
                           enableUndistortion,
                           boardSocket,
                           cameraName,
                           imageOrientation,
                           fps,
                           numFramesPoolRaw,
                           modulationFrequenciesHz);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::ToFProperties>;
