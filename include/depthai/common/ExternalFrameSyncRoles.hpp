#pragma once
#include <cstdint>
#include <iostream>
#include <string>

namespace dai {
/**
 * Which external frame sync role the device should have.
 *
 * AUTO_DETECT lets the device choose MASTER or SLAVE, or STANDALONE when it cannot use the FSYNC pin.
 */
enum class ExternalFrameSyncRole : int32_t {
    AUTO_DETECT = -1,

    MASTER,

    SLAVE,

    /**
     * On-board frame sync only.
     * The device neither drives nor follows the external FSYNC pin and leaves it free.
     */
    STANDALONE,
};

inline std::string toString(ExternalFrameSyncRole role) {
    switch(role) {
        case ExternalFrameSyncRole::AUTO_DETECT:
            return "AUTO DETECT";
        case ExternalFrameSyncRole::MASTER:
            return "MASTER";
        case ExternalFrameSyncRole::SLAVE:
            return "SLAVE";
        case ExternalFrameSyncRole::STANDALONE:
            return "STANDALONE";
        default:
            return "UNKNOWN";
    }
}

}  // namespace dai

inline std::ostream& operator<<(std::ostream& out, const dai::ExternalFrameSyncRole& socket) {
    return out << dai::toString(socket);
}
