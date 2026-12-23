#pragma once

#include "depthai/pipeline/DropGroupConfig.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai {

/// NodeIo informations such as name, type, ...
struct NodeIoInfo {
    enum class Type { MSender, SSender, MReceiver, SReceiver };

    std::string group;
    std::string name;
    Type type = Type::SReceiver;
    bool blocking = true;
    int queueSize = 8;
    bool waitForMessage = false;
    uint32_t id;
    DropGroupConfig dropGroup;
};

DEPTHAI_SERIALIZE_EXT_DECL(NodeIoInfo, group, name, type, blocking, queueSize, waitForMessage, id, dropGroup);

}  // namespace dai
