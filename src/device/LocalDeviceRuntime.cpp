#include "device/LocalDeviceRuntime.hpp"

namespace dai {
namespace detail {

#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
std::shared_ptr<LocalDeviceRuntime> createLocalDeviceRuntime();  // Defined by the device runtime (device/rvc4/src/LocalDevice.cpp)
#endif

bool hasLocalDeviceRuntime() {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    return true;
#else
    return false;
#endif
}

std::shared_ptr<LocalDeviceRuntime> getLocalDeviceRuntime() {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    static const auto* runtime = new std::shared_ptr<LocalDeviceRuntime>(createLocalDeviceRuntime());  // Never destroyed: device threads outlive main()
    return *runtime;
#else
    return nullptr;
#endif
}

}  // namespace detail
}  // namespace dai
