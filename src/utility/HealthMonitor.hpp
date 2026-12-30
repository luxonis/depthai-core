#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include "depthai/pipeline/PipelineHealth.hpp"
#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "utility/SensorHealth.hpp"

namespace dai {

class Device;
namespace node {
namespace internal {
class XLinkInHost;
}  // namespace internal
}  // namespace node

namespace utility {

class SensorMonitor {  // Fed by the threads that receive the streams, read by the monitor thread
   public:
    using TimePoint = std::chrono::steady_clock::time_point;

    SensorMonitor(PartHealth identity, float fps);
    void onMessage(const void* stream, const ADatatype& message, TimePoint now);
    void restart(TimePoint now);
    void postponeSilence(TimePoint now);
    PartHealth evaluate(TimePoint now, bool reachesHost) const;
    void checkLens(bool othersSteady);          // Checks the newest sampled image, called by the monitor thread only
    std::optional<float> lightChange() const;   // Called by the monitor thread only
    void setLensFromDevice(LensHealth result);  // The device checks the lens itself, so the host samples no images

   private:
    void finishWindow();
    void clearWindow(TimePoint now);

    mutable std::mutex mtx;
    PartHealth health;  // Result of the last complete window
    std::chrono::duration<float> silenceTimeout;
    TimePoint lastMessage;
    const void* sampledStream = nullptr;
    std::size_t samples = 0;
    TimePoint lastSample;
    TimePoint windowStart;
    ImageHealthCheck image;
    std::vector<IMUPacket> packets;
    std::vector<std::uint8_t> lensImage;  // Newest sampled luma, not checked yet
    std::size_t lensWidth = 0;
    std::size_t lensHeight = 0;
    float lensExposure = 1.0f;
    bool lensUnreadable = false;
    bool lensRestart = true;
    bool lensOnDevice = false;
    LensHealth lens = LensHealth::LEARNING;
    LensHealthCheck lensCheck;
};

class HealthMonitor {
   public:
    using Callback = std::function<void(const PartHealth&)>;

    std::shared_ptr<SensorMonitor> addSensor(const std::shared_ptr<Device>& device, HealthPart part, CameraBoardSocket socket, float fps);
    void addBridge(const std::shared_ptr<Device>& device,
                   const std::shared_ptr<node::internal::XLinkInHost>& bridge,
                   const std::shared_ptr<SensorMonitor>& sensor);  // sensor is null for streams of other nodes
    void restart();
    void update(const std::shared_ptr<const Callback>& callback);
    std::vector<PartHealth> get() const;

   private:
    struct Sensor {
        std::shared_ptr<SensorMonitor> monitor;
        CameraBoardSocket socket;
        bool reachesHost = false;
    };
    struct MonitoredDevice {
        std::shared_ptr<Device> device;
        std::vector<Sensor> sensors;
        std::vector<std::shared_ptr<node::internal::XLinkInHost>> bridges;
        PartHealth temperature;
        SensorMonitor::TimePoint nextTemperatureReading;
        SensorMonitor::TimePoint nextLensReading;
    };

    MonitoredDevice& getMonitored(const std::shared_ptr<Device>& device);

    std::vector<MonitoredDevice> devices;
    mutable std::mutex mtx;
    std::vector<PartHealth> latest;
};

}  // namespace utility
}  // namespace dai
