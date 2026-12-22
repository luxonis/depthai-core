#pragma once

#include <cstdint>
#include <limits>

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * The inputs of a drop group hand out frames only in complete sets: one frame per input, all of one capture instant
 * (timestamps within the tolerance). When one input loses the frame of an instant, every input of the group drops it.
 * Create a group with Pipeline::createDropGroup and add inputs to it with Node::Input::setDropGroup.
 */
struct DropGroup {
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

DEPTHAI_SERIALIZE_EXT_DECL(DropGroup, id, toleranceNs, timeoutNs, spread);

}  // namespace dai
