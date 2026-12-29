#pragma once

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * Chip temperature information.
 *
 * Multiple temperature measurement points and their average
 */
struct ChipTemperature {
    /**
     *  CPU Subsystem
     */
    float css = 0.f;
    /**
     *  Media Subsystem
     */
    float mss = 0.f;
    /**
     *  Shave Array
     */
    float upa = 0.f;
    /**
     *  DRAM Subsystem
     */
    float dss = 0.f;
    /**
     *  Average of measurements
     */
    float average = 0.f;
};

DEPTHAI_SERIALIZE_EXT_DECL(ChipTemperature, css, mss, upa, dss, average);

}  // namespace dai