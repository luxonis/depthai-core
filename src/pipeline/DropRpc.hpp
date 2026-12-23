#pragma once

#include <cstdint>

namespace dai {

namespace drop_rpc {  // Drop group calls between the host and the devices, on the timesync RPC (RVC2 firmware too)
enum Method : uint16_t {
    READY = 32,     // a part -> the host's collector: it has the set
    SKIP = 33,      // a part -> the collector: it lost the set
    GO = 34,        // the collector -> each part
    DROP = 35,      // the collector -> each part
    DOWN = 36,      // across a bridge: the receiving end will not get the slot
    UP = 37,        // across a bridge: nobody at the receiving end wants the slot
    TOLERANCE = 38  // the host -> each place of a group: the group's new tolerance
};
#pragma pack(push, 1)
struct Call {
    int64_t id;  // the group, or for DOWN and UP the device node of the bridge
    int64_t slotNs;
    int64_t toleranceNs;
};
#pragma pack(pop)
}  // namespace drop_rpc

}  // namespace dai
