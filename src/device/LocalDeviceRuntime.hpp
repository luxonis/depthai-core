#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "depthai/log/LogMessage.hpp"

namespace dai {
class Memory;
class Node;
class Pipeline;

namespace detail {

constexpr const char* LOCAL_DEVICE_NAME = "local";  // The device that is this process: Device() of a device build opens it

class LocalDeviceRuntime {  // The device code that a device build of depthai-core links (device/rvc4 on RVC4)
   public:
    virtual ~LocalDeviceRuntime() = default;

    virtual std::string getDeviceId() = 0;
    virtual std::vector<std::uint8_t> call(std::vector<std::uint8_t> packedRpcRequest) = 0;
    virtual void setLogCallback(std::function<void(LogMessage)> callback) = 0;
    virtual std::shared_ptr<Node> createNode(const std::string& name) = 0;  // nullptr: no implementation in this process
    virtual void prepareBuild(Pipeline& pipeline) = 0;                      // Before the build stages of a pipeline with nodes on this device
    virtual void finishBuild(Pipeline& pipeline) = 0;
    virtual bool lendToApp(const std::shared_ptr<Memory>& memory) = 0;  // The app may keep it as long as it wants. False: the app needs a copy
    virtual void close() = 0;  // The Device of this process closed: the device code ends with the process, as the firmware ends with its session
};

bool hasLocalDeviceRuntime();
std::shared_ptr<LocalDeviceRuntime> getLocalDeviceRuntime();  // Created at the first call; nullptr without a runtime

}  // namespace detail
}  // namespace dai
