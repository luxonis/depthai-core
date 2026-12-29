#pragma once

#include <map>

#include "depthai/common/CameraBoardSocket.hpp"
#include "utility/LensHealth.hpp"

namespace dai {

class DeviceBase;

class DeviceLensHealth {
   public:
    static std::map<CameraBoardSocket, utility::LensHealth> read(DeviceBase& device);  // Of each camera that checks its lens on the device (RVC4)
};

}  // namespace dai
