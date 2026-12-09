// A DeviceInfo made from a device name has no platform until the device connects. After a crash and a reconnect
// that failed, the host restored that DeviceInfo, so close() took an RVC2 for a device with a gate (RVC4) and
// called its gate, which an RVC2 does not have: the host crashed (null pointer) and got no crash dump.
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "depthai/depthai.hpp"
#include "utility/Environment.hpp"

using namespace std::chrono_literals;

namespace {

class ScopedEnvVar {
   public:
    ScopedEnvVar(std::string key, std::optional<std::string> value) : key(std::move(key)) {
        if(const char* existing = std::getenv(this->key.c_str())) {
            previous = std::string(existing);
        }
        if(value.has_value()) {
            dai::utility::setEnv(this->key, *value);
        } else {
            dai::utility::unsetEnv(this->key);
        }
    }

    ~ScopedEnvVar() {
        if(previous.has_value()) {
            dai::utility::setEnv(key, *previous);
        } else {
            dai::utility::unsetEnv(key);
        }
    }

   private:
    std::string key;
    std::optional<std::string> previous;
};

}  // namespace

TEST_CASE("RVC2 opened by name closes after a crash and a failed reconnect") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "1");  // ms: a PoE device needs seconds to reboot, so the reconnect fails
    ScopedEnvVar crashdump("DEPTHAI_CRASHDUMP", std::nullopt);        // Crash dump collection on
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", "30000");

    // Only RVC2 has no gate, and a USB device is back within the reconnect timeout, so its reconnect succeeds.
    // A PoE device stays in use for a few seconds after the previous test closed it.
    std::optional<dai::DeviceInfo> poeRvc2;
    const auto searchDeadline = std::chrono::steady_clock::now() + 30s;
    while(!poeRvc2 && std::chrono::steady_clock::now() < searchDeadline) {
        for(const auto& info : dai::Device::getAllAvailableDevices()) {
            if(info.platform == X_LINK_MYRIAD_X && info.protocol == X_LINK_TCP_IP) {
                poeRvc2 = info;
                break;
            }
        }
        if(!poeRvc2) std::this_thread::sleep_for(1s);
    }
    if(!poeRvc2) {
        SKIP("Needs an RVC2 PoE device");
    }
    const dai::DeviceInfo byName(poeRvc2->name);
    REQUIRE(byName.platform == X_LINK_ANY_PLATFORM);

    std::mutex dumpMutex;  // Before the device: its callbacks use them
    int dumps = 0;
    std::atomic<bool> reconnected{false};
    auto device = std::make_shared<dai::Device>(byName);
    REQUIRE(device->getDeviceInfo().platform == X_LINK_MYRIAD_X);
    device->setMaxReconnectionAttempts(1, [&](dai::DeviceBase::ReconnectionStatus status) {
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTED) reconnected = true;
    });
    device->registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump>) {
        std::lock_guard<std::mutex> lock(dumpMutex);
        dumps++;
    });

    dai::Pipeline pipeline(device);  // The host reconnects only a device that runs a pipeline
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto outputQueue = camera->requestOutput(std::make_pair(640, 400))->createOutputQueue();
    pipeline.start();
    bool timedOut = false;
    REQUIRE(outputQueue->get<dai::ImgFrame>(15s, timedOut) != nullptr);
    REQUIRE_FALSE(timedOut);

    device->crashDevice();
    // The reconnect fails and the pipeline stops, which closes the device
    const auto deadline = std::chrono::steady_clock::now() + 60s;
    while(pipeline.isRunning() && !reconnected && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(100ms);
    }
    if(reconnected) {
        SKIP("The device rebooted before the host saw it gone, so the reconnect succeeded");
    }
    REQUIRE_FALSE(pipeline.isRunning());
    pipeline.stop();

    REQUIRE(device->getDeviceInfo().platform == X_LINK_MYRIAD_X);
    device->close();  // Waits for a close that the stopping pipeline started
    REQUIRE(device->isClosed());
    std::lock_guard<std::mutex> lock(dumpMutex);
    REQUIRE(dumps == 1);  // close() of an RVC2 collects the crash dump of the failed reconnect
}
