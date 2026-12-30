#include "utility/HealthMonitor.hpp"

#include <algorithm>
#include <exception>
#include <map>
#include <string>
#include <utility>

#include "depthai/device/Device.hpp"
#include "depthai/pipeline/node/internal/XLinkInHost.hpp"
#include "device/DeviceLensHealth.hpp"
#include "utility/Logging.hpp"

namespace dai {
namespace utility {

namespace {

using std::chrono::steady_clock;

constexpr auto WINDOW = std::chrono::seconds(10);  // A problem must last this long
constexpr auto IMAGE_SAMPLE_PERIOD = std::chrono::seconds(1);
constexpr auto IMU_SAMPLE_PERIOD = std::chrono::milliseconds(100);
constexpr std::size_t MIN_IMAGE_SAMPLES = 5;
constexpr std::size_t MIN_IMU_SAMPLES = 50;
constexpr float MIN_FRAMES_IN_SILENCE = 3.0f;  // For cameras slower than one frame per WINDOW / 3
constexpr auto TEMPERATURE_PERIOD = std::chrono::seconds(10);
constexpr auto LENS_PERIOD = std::chrono::seconds(1);
constexpr float TEMPERATURE_HYSTERESIS_CELSIUS = 5.0f;

std::string describe(const PartHealth& health) {
    switch(health.part) {
        case HealthPart::CAMERA:
            return "Camera " + toString(health.socket);
        case HealthPart::IMU:
            return "The IMU";
        case HealthPart::TEMPERATURE:
        default:
            return "The temperature";
    }
}

void updateTemperature(Device& device, PartHealth& health) {
    try {
        const float temperature = getHottestChipTemperature(device);
        const bool wasHot = health.status == HealthStatus::WARNING;
        const bool isHot = temperature >= MAX_CHIP_TEMPERATURE_CELSIUS - (wasHot ? TEMPERATURE_HYSTERESIS_CELSIUS : 0.0f);
        health.status = isHot ? HealthStatus::WARNING : HealthStatus::GOOD;
        health.message = isHot ? describeHotChip(temperature) : "";
    } catch(const std::exception& ex) {
        health.status = HealthStatus::UNKNOWN;
        health.message = std::string("The device did not report its chip temperature: ") + ex.what();
    }
}

bool hasData(const IMUReport& report) {
    return report.tsDevice.sec != 0 || report.tsDevice.nsec != 0;
}

}  // namespace

SensorMonitor::SensorMonitor(PartHealth identity, float fps) : health(std::move(identity)), silenceTimeout(WINDOW) {
    if(fps > 0.0f) silenceTimeout = std::max(silenceTimeout, std::chrono::duration<float>(MIN_FRAMES_IN_SILENCE / fps));
}

void SensorMonitor::restart(TimePoint now) {
    std::lock_guard<std::mutex> lock(mtx);
    lastMessage = now;
    health.status = HealthStatus::UNKNOWN;
    health.message = "Not checked yet.";
    clearWindow(now);
    lensImage.clear();
    lensUnreadable = false;
    lensRestart = true;
    lensOnDevice = false;
    lens = LensHealth::LEARNING;
}

void SensorMonitor::postponeSilence(TimePoint now) {
    std::lock_guard<std::mutex> lock(mtx);
    lastMessage = now;
}

void SensorMonitor::clearWindow(TimePoint now) {
    windowStart = now;
    sampledStream = nullptr;
    samples = 0;
    image = {};
    packets.clear();
}

void SensorMonitor::onMessage(const void* stream, const ADatatype& message, TimePoint now) {
    std::lock_guard<std::mutex> lock(mtx);
    lastMessage = now;
    if(sampledStream != nullptr && (stream != sampledStream || now - lastSample < (health.part == HealthPart::IMU ? IMU_SAMPLE_PERIOD : IMAGE_SAMPLE_PERIOD))) {
        return;
    }

    if(const auto* frame = dynamic_cast<const ImgFrame*>(&message)) {
        image.add(*frame);
        if(!lensOnDevice) {
            lensUnreadable = !copyLuma(*frame, lensImage, lensWidth, lensHeight);
            lensExposure = std::chrono::duration<float, std::micro>(frame->getExposureTime()).count() * static_cast<float>(frame->getSensitivity());
        }
    } else if(const auto* imu = dynamic_cast<const IMUData*>(&message)) {
        if(imu->packets.empty()) return;
        packets.push_back(imu->packets.back());
    }
    sampledStream = stream;
    lastSample = now;
    ++samples;
    if(now - windowStart >= WINDOW && samples >= (health.part == HealthPart::IMU ? MIN_IMU_SAMPLES : MIN_IMAGE_SAMPLES)) {
        finishWindow();
        clearWindow(now);
    }
}

void SensorMonitor::finishWindow() {
    health.status = HealthStatus::GOOD;
    health.message.clear();
    if(health.part == HealthPart::CAMERA) {
        if(image.result() == ImageHealth::FROZEN) {  // Black and blank images are left to the lens check, which knows this camera's view
            health.status = HealthStatus::WARNING;
            health.message = describeImageProblem(health.socket, ImageHealth::FROZEN);
        }
        return;
    }
    const auto imu = checkImuHealth(packets);
    const bool accelerometerStuck = imu.accelerometerStuck && hasData(packets.back().acceleroMeter);
    if(accelerometerStuck || (imu.gyroscopeStuck && hasData(packets.back().gyroscope))) {
        health.status = HealthStatus::WARNING;
        health.message = describeStuckImu(accelerometerStuck);
    }
}

PartHealth SensorMonitor::evaluate(TimePoint now, bool reachesHost) const {
    std::lock_guard<std::mutex> lock(mtx);
    auto result = health;
    if(!reachesHost) {
        if(!lensOnDevice) {
            result.status = HealthStatus::UNKNOWN;
            result.message = describe(health) + " sends no data to the host, so it is not checked.";
            return result;
        }
        result.status = HealthStatus::GOOD;  // Only the lens is checked, by the device
        result.message.clear();
    } else if(now - lastMessage > silenceTimeout) {
        result.status = HealthStatus::WARNING;
        result.message = describe(health) + " sends no data. Unless the application stopped it or it waits for a trigger, restart the device.";
        return result;
    }
    if(health.part == HealthPart::CAMERA && result.status != HealthStatus::WARNING && (lensUnreadable || lens != LensHealth::GOOD)) {
        const bool isLensProblem = !lensUnreadable && (lens == LensHealth::COVERED || lens == LensHealth::PARTLY_COVERED || lens == LensHealth::BLURRY);
        result.status = isLensProblem ? HealthStatus::WARNING : HealthStatus::UNKNOWN;
        result.message = lensUnreadable ? describeUnreadableImage(health.socket) : describeLensHealth(health.socket, lens);
    }
    return result;
}

void SensorMonitor::setLensFromDevice(LensHealth result) {
    std::lock_guard<std::mutex> lock(mtx);
    lensOnDevice = true;
    lensUnreadable = false;
    lensImage.clear();
    lens = result;
}

void SensorMonitor::checkLens(bool othersSteady) {
    std::vector<std::uint8_t> luma;
    std::size_t width = 0;
    std::size_t height = 0;
    float exposure = 1.0f;
    {
        std::lock_guard<std::mutex> lock(mtx);
        if(std::exchange(lensRestart, false)) lensCheck = {};
        luma.swap(lensImage);
        width = lensWidth;
        height = lensHeight;
        exposure = lensExposure;
    }
    if(luma.empty()) return;
    const auto result = lensCheck.add(luma.data(), width, height, width, exposure, othersSteady);
    std::lock_guard<std::mutex> lock(mtx);
    if(!lensRestart) lens = result;
}

std::optional<float> SensorMonitor::lightChange() const {
    return lensCheck.lightChange();
}

HealthMonitor::MonitoredDevice& HealthMonitor::getMonitored(const std::shared_ptr<Device>& device) {
    const auto it = std::find_if(devices.begin(), devices.end(), [&](const MonitoredDevice& monitored) { return monitored.device == device; });
    if(it != devices.end()) return *it;
    MonitoredDevice monitored;
    monitored.device = device;
    monitored.temperature.deviceId = device->getDeviceInfo().getDeviceId();
    monitored.temperature.part = HealthPart::TEMPERATURE;
    return devices.emplace_back(std::move(monitored));
}

std::shared_ptr<SensorMonitor> HealthMonitor::addSensor(const std::shared_ptr<Device>& device, HealthPart part, CameraBoardSocket socket, float fps) {
    auto& monitored = getMonitored(device);
    PartHealth identity;
    identity.deviceId = monitored.temperature.deviceId;
    identity.part = part;
    identity.socket = socket;
    return monitored.sensors.emplace_back(Sensor{std::make_shared<SensorMonitor>(std::move(identity), fps), socket}).monitor;
}

void HealthMonitor::addBridge(const std::shared_ptr<Device>& device,
                              const std::shared_ptr<node::internal::XLinkInHost>& bridge,
                              const std::shared_ptr<SensorMonitor>& sensor) {
    auto& monitored = getMonitored(device);
    monitored.bridges.push_back(bridge);
    if(!sensor) return;
    bridge->setMessageObserver([sensor, stream = bridge.get()](const ADatatype& message) { sensor->onMessage(stream, message, steady_clock::now()); });
    for(auto& entry : monitored.sensors) {
        if(entry.monitor == sensor) entry.reachesHost = true;
    }
}

void HealthMonitor::restart() {
    const auto now = steady_clock::now();
    for(auto& monitored : devices) {
        for(auto& sensor : monitored.sensors) sensor.monitor->restart(now);
        monitored.temperature.status = HealthStatus::UNKNOWN;
        monitored.nextTemperatureReading = now;
        monitored.nextLensReading = now;
    }
    std::lock_guard<std::mutex> lock(mtx);
    latest.clear();
}

void HealthMonitor::update(const std::shared_ptr<const Callback>& callback) {
    const auto now = steady_clock::now();
    std::vector<PartHealth> current;
    for(auto& monitored : devices) {
        const bool isRunning = !monitored.device->isClosed() && monitored.device->getDeviceState() == DeviceState::RUNNING;
        const bool isHostBusy = std::any_of(monitored.bridges.begin(), monitored.bridges.end(), [](const auto& bridge) { return bridge->isSending(); });
        std::map<CameraBoardSocket, LensHealth> deviceLenses;
        if(isRunning && now >= monitored.nextLensReading && monitored.device->getPlatform() == Platform::RVC4) {
            monitored.nextLensReading = now + LENS_PERIOD;
            try {
                deviceLenses = DeviceLensHealth::read(*monitored.device);
            } catch(const std::exception& ex) {
                logger::debug("The device did not report its lens checks, so the host checks the streamed images: {}", ex.what());
            }
        }
        for(auto& sensor : monitored.sensors) {
            if(!isRunning) sensor.monitor->restart(now);
            if(isHostBusy) sensor.monitor->postponeSilence(now);  // A full blocking queue in the application stops the streams too
            const auto deviceLens = deviceLenses.find(sensor.socket);
            if(deviceLens != deviceLenses.end()) sensor.monitor->setLensFromDevice(deviceLens->second);
            const bool othersSteady = std::any_of(monitored.sensors.begin(), monitored.sensors.end(), [&](const Sensor& other) {
                return &other != &sensor && other.monitor->lightChange().value_or(0.0f) > LensHealthCheck::STEADY_LIGHT;
            });
            sensor.monitor->checkLens(othersSteady);
            current.push_back(sensor.monitor->evaluate(now, sensor.reachesHost));
        }
        if(isRunning && now >= monitored.nextTemperatureReading) {
            monitored.nextTemperatureReading = now + TEMPERATURE_PERIOD;
            updateTemperature(*monitored.device, monitored.temperature);
        }
        current.push_back(monitored.temperature);
    }

    std::vector<PartHealth> previous;
    {
        std::lock_guard<std::mutex> lock(mtx);
        previous = std::exchange(latest, current);
    }
    for(std::size_t i = 0; i < current.size(); ++i) {
        const bool isWarning = current[i].status == HealthStatus::WARNING;
        const bool wasWarning = i < previous.size() && previous[i].status == HealthStatus::WARNING;
        if(isWarning == wasWarning) continue;
        if(isWarning) {
            logger::warn("Device {}: {}", current[i].deviceId, current[i].message);
        } else {
            logger::info("Device {}: {} is no longer reported as a problem.", current[i].deviceId, describe(current[i]));
        }
        if(!callback || !*callback) continue;
        try {
            (*callback)(current[i]);
        } catch(const std::exception& ex) {
            logger::error("The health callback failed: {}", ex.what());
        }
    }
}

std::vector<PartHealth> HealthMonitor::get() const {
    std::lock_guard<std::mutex> lock(mtx);
    return latest;
}

}  // namespace utility
}  // namespace dai
