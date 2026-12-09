#pragma once

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * Chip temperature information.
 *
 * Multiple temperature measurement points and their average
 */
struct ChipTemperatureRVC4 {
    /**
     *  CPU Subsystem
     */
    float cpuss = 0.f;
    /**
     *  GPU Subsystem
     */
    float gpuss = 0.f;
    /**
     *  Modem Subsystem
     */
    float mdmss = 0.f;
    /**
     *  Video
     */
    float video = 0.f;
    /**
     *  DDR Memory
     */
    float ddr = 0.f;
    /**
     *  Camera
     */
    float camera = 0.f;
    /**
     *  Average of measurements
     */
    float average = 0.f;
};

DEPTHAI_SERIALIZE_EXT_DECL(ChipTemperatureRVC4, cpuss, gpuss, mdmss, video, ddr, camera, average);

}  // namespace dai