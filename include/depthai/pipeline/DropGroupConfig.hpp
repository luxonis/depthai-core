#pragma once

#include <cstdint>
#include <limits>

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * The settings of a drop group (see DropGroup), as the pipeline schema takes them to each place
 */
struct DropGroupConfig {
    static constexpr int64_t NO_TIMEOUT = std::numeric_limits<int64_t>::max();

    /// Unique in the pipeline, -1 means no group
    int32_t id = -1;
    /// Frames whose timestamps differ by at most this much are one capture instant
    int64_t toleranceNs = 0;
    /// How long a frame waits for the rest of its set before the group drops it with a warning, NO_TIMEOUT waits forever
    int64_t timeoutNs = 1000000000;
    /// Set when the pipeline is built: the inputs of the group run in more than one place (the host and devices)
    bool spread = false;
};

DEPTHAI_SERIALIZE_EXT_DECL(DropGroupConfig, id, toleranceNs, timeoutNs, spread);

}  // namespace dai
