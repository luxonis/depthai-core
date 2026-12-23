#include <spdlog/fmt/fmt.h>
#include <unistd.h>

#include <algorithm>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <mutex>
#include <stdexcept>

#include "DeviceRuntime.hpp"
#include "camera/HalBufferMemory.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/pipeline/DeviceNodeGroup.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/Script.hpp"
#include "device/LocalDeviceRuntime.hpp"
#include "pipeline/MemoryPool.hpp"
#include "pipeline/PipelineBuilder.hpp"
#include "utilities/AcceleratorMemory.hpp"
#include "utilities/DeviceTelemetry.hpp"
#include "utilities/GstBufferMemory.hpp"
#include "utilities/OSUtils.hpp"

namespace dai {
namespace detail {
namespace {

std::string executablePath() {
    char path[PATH_MAX];
    const auto length = readlink("/proc/self/exe", path, sizeof(path) - 1);
    return length > 0 ? std::string(path, static_cast<std::size_t>(length)) : std::string();
}

void exitWithoutStaticDestructors(int status, void*) {  // As the firmware's _exit(0): the device threads still run and use the static objects
    std::cout.flush();
    std::fflush(nullptr);
    _exit(status);
}

bool runsOnLocalDevice(const std::shared_ptr<Node>& node) {
    const auto deviceNode = std::dynamic_pointer_cast<DeviceNode>(node);
    return deviceNode != nullptr && deviceNode->getDevice() != nullptr && deviceNode->getDevice()->isLocal();
}

class LocalDevice final : public LocalDeviceRuntime {
   public:
    LocalDevice() {
        installCrashHandler();                     // Before the camera HAL installs its signal catcher, which chains to it
        DeviceTelemetry::getInstance().disable();  // A device build has no telemetry upload (no curl), and no XLink host to pass the events to
        initDeviceRuntime(executablePath());
        auto& builder = gate::PipelineBuilder::getInstance();
        builder.setLogEventCallback([this](LogMessage message) {
            std::lock_guard<std::mutex> lock(logMtx);
            if(logCallback) logCallback(std::move(message));
        });
        builder.init();
        builder.setLogLevel(LogLevel::OFF);  // The device logs reach the console through Device, as from a device over XLink
        registerDeviceRpcHandlers(server);
        loadCameraCalibrations();
        on_exit(&exitWithoutStaticDestructors, nullptr);  // close() registers it again, to run before the static destructors of later objects
    }

    std::string getDeviceId() override {
        return gate::getSerialNumber();
    }

    std::vector<std::uint8_t> call(std::vector<std::uint8_t> packedRpcRequest) override {
        std::lock_guard<std::mutex> lock(rpcMtx);  // The handlers expect one call at a time, as from the XLink RPC thread
        return server.execute(std::move(packedRpcRequest));
    }

    void setLogCallback(std::function<void(LogMessage)> callback) override {
        std::lock_guard<std::mutex> lock(logMtx);
        logCallback = std::move(callback);
    }

    std::shared_ptr<Node> createNode(const std::string& name) override {
        if(name == node::Script::NAME) {
            throw std::runtime_error("The Script node does not run in an app on the device: put its code in a host node (ThreadedHostNode)");
        }
        auto node = gate::PipelineBuilder::getInstance().createNode(name);
        if(node != nullptr) {
            std::lock_guard<std::mutex> lock(nodesMtx);
            nodes.push_back(node);
        }
        return node;
    }

    void prepareBuild(Pipeline& pipeline) override {
        for(const auto& node : pipeline.getAllNodes()) {
            if(!runsOnLocalDevice(node)) continue;
            if(!isImplementation(node)) {
                if(std::dynamic_pointer_cast<DeviceNodeGroup>(node) != nullptr) continue;
                throw std::runtime_error(fmt::format("Node '{}' has no implementation that runs on the device", node->getName()));
            }
            std::static_pointer_cast<DeviceNode>(node)->getProperties();  // Copies API-side state, such as Camera::initialControl, into the properties
            node->getAssetManager().setRootPath(fmt::format("/node/{}/", node->id));
        }
        gate::PipelineBuilder::getInstance().prepareLocalBuild(pipeline);
    }

    void finishBuild(Pipeline&) override {
        gate::PipelineBuilder::getInstance().finishLocalBuild();
    }

    bool lendToApp(const std::shared_ptr<Memory>& memory) override {
        if(auto* lease = std::get_deleter<gate::MemoryPool::Lease>(memory)) return lease->lend();
        if(auto* cameraBuffer = dynamic_cast<gate::HalBufferMemory*>(memory.get())) return cameraBuffer->lend();
        if(auto* view = dynamic_cast<AcceleratorMemory*>(memory.get()); view != nullptr && view->getSource() != nullptr) return lendToApp(view->getSource());
        return dynamic_cast<gate::GstBufferMemory*>(memory.get()) == nullptr;  // A decoder has a fixed set of buffers; other memory is made for its message
    }

    void close() override {
        setLogCallback(nullptr);
        on_exit(&exitWithoutStaticDestructors, nullptr);
    }

   private:
    bool isImplementation(const std::shared_ptr<Node>& node) {
        std::lock_guard<std::mutex> lock(nodesMtx);
        return std::find(nodes.begin(), nodes.end(), node) != nodes.end();
    }

    DeviceRpcServer server;
    std::mutex rpcMtx;
    std::mutex logMtx;
    std::function<void(LogMessage)> logCallback;
    std::mutex nodesMtx;
    std::vector<std::shared_ptr<Node>> nodes;  // Never destroyed, as in the firmware: the device node destructors are unsafe while device threads run
};

}  // namespace

std::shared_ptr<LocalDeviceRuntime> createLocalDeviceRuntime() {
    return std::make_shared<LocalDevice>();
}

}  // namespace detail
}  // namespace dai
