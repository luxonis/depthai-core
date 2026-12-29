#pragma once

#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * MemoryInfo structure
 *
 * Free, remaining and total memory stats
 */
struct MemoryInfo {
    int64_t remaining = 0;
    int64_t used = 0;
    int64_t total = 0;
};

DEPTHAI_SERIALIZE_EXT_DECL(MemoryInfo, remaining, used, total);

}  // namespace dai