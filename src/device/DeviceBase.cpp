#include "depthai/device/DeviceBase.hpp"

// std
#include <XLink/XLinkPublicDefines.h>
#include <spdlog/fmt/ostr.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

// shared
#include "depthai-bootloader-shared/Bootloader.hpp"
#include "depthai-bootloader-shared/XLinkConstants.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/device/CrashDump.hpp"
#include "depthai/log/LogConstants.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/log/LogMessage.hpp"
#include "depthai/pipeline/Assets.hpp"
#include "depthai/utility/Serialization.hpp"
#include "depthai/xlink/XLinkConstants.hpp"

// project
#include "DeviceLogger.hpp"
#include "DeviceRpc.hpp"
#include "depthai/build/version.hpp"
#include "depthai/device/EepromError.hpp"
#include "depthai/pipeline/node/internal/XLinkIn.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "device/DeviceGate.hpp"
#include "device/StereoPairUtils.hpp"
#include "pipeline/Pipeline.hpp"
#include "properties/GlobalProperties.hpp"
#include "utility/EepromDataParser.hpp"
#include "utility/Environment.hpp"
#include "utility/Files.hpp"
#include "utility/HolisticRecordReplay.hpp"
#include "utility/Initialization.hpp"
#include "utility/PimplImpl.hpp"
#include "utility/Resources.hpp"
#include "utility/StartupNotifications.hpp"
#include "utility/spdlog-fmt.hpp"

// libraries
#include "XLink/XLink.h"
#include "XLink/XLinkTime.h"
#include "device/CrashDumpManager.hpp"
#include "nanorpc/core/client.h"
#include "nanorpc/packer/nlohmann_msgpack.h"
#include "spdlog/details/os.h"
#include "spdlog/fmt/bin_to_hex.h"
#include "spdlog/fmt/chrono.h"
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/spdlog.h"
#include "utility/LogCollection.hpp"
#include "utility/Logging.hpp"
#include "utility/Telemetry.hpp"

namespace {

struct ScopedRpcTimeout {
   public:
    static thread_local std::optional<std::chrono::milliseconds> tlRpcTimeout;

    explicit ScopedRpcTimeout(std::optional<std::chrono::milliseconds> timeout) : prev(tlRpcTimeout) {
        tlRpcTimeout = timeout;
    }
    ~ScopedRpcTimeout() {
        tlRpcTimeout = prev;
    }

    ScopedRpcTimeout(const ScopedRpcTimeout&) = delete;
    ScopedRpcTimeout& operator=(const ScopedRpcTimeout&) = delete;

    std::optional<std::chrono::milliseconds> prev;
};

thread_local std::optional<std::chrono::milliseconds> ScopedRpcTimeout::tlRpcTimeout;

std::optional<std::chrono::milliseconds> currentRpcTimeout() {
    return ScopedRpcTimeout::tlRpcTimeout;
}

bool isDebuggerEnabled() {
    return dai::utility::getEnvAs<bool>("DEPTHAI_DEBUGGER", false);
}

dai::CameraBoardSocket validatePhysicalCBASocket(dai::CameraBoardSocket cbaSocket) {
    if(cbaSocket == dai::CameraBoardSocket::AUTO || cbaSocket == dai::CameraBoardSocket::CBA) {
        throw std::runtime_error("CBA EEPROM access requires a physical CBA socket.");
    }
    return cbaSocket;
}

bool validateCBACalibrationData(const dai::CBACalibrationHandler& calibrationDataHandler) {
    const auto eepromData = calibrationDataHandler.getEepromData();
    const auto& cameraData = eepromData.cameraData;
    return cameraData.size() == 1 && cameraData.find(dai::CameraBoardSocket::CBA) != cameraData.end();
}

std::string lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

std::string telemetryProtocolName(XLinkProtocol_t protocol) {
    switch(protocol) {
        case X_LINK_USB_VSC:
        case X_LINK_USB_CDC:
        case X_LINK_USB_EP:
            return "usb";
        case X_LINK_TCP_IP:
        case X_LINK_TCP_IP_OR_LOCAL_SHDMEM:
            return "ethernet";
        case X_LINK_PCIE:
        case X_LINK_IPC:
        case X_LINK_LOCAL_SHDMEM:
        case X_LINK_ANY_PROTOCOL:
        case X_LINK_NMB_OF_PROTOCOLS:
            return "unknown";
        default:
            return "unknown";
    }
}

std::string telemetryProtocolSpeed(XLinkProtocol_t protocol, dai::UsbSpeed speed) {
    if(protocol == X_LINK_USB_VSC || protocol == X_LINK_USB_CDC || protocol == X_LINK_USB_EP) {
        switch(speed) {
            case dai::UsbSpeed::SUPER:
            case dai::UsbSpeed::SUPER_PLUS:
                return "usb3";
            case dai::UsbSpeed::LOW:
            case dai::UsbSpeed::FULL:
            case dai::UsbSpeed::HIGH:
                return "usb2";
            case dai::UsbSpeed::UNKNOWN:
            default:
                return "unknown";
        }
    }
    return "unknown";
}

bool isLoopbackDeviceName(std::string name) {
    name = lowercase(std::move(name));
    return name == "localhost" || name == "::1" || name == "[::1]" || name.rfind("127.", 0) == 0;
}

std::optional<std::chrono::milliseconds> waitForDestroyedSessionExit(dai::DeviceGate& gate, std::chrono::milliseconds timeout) {
    using namespace std::chrono;
    constexpr auto pollInterval = milliseconds(20);
    const auto start = steady_clock::now();
    while(gate.getState() == dai::DeviceGate::SessionState::DESTROYED) {
        if(steady_clock::now() - start >= timeout) {
            return std::nullopt;
        }
        std::this_thread::sleep_for(pollInterval);
    }
    return duration_cast<milliseconds>(steady_clock::now() - start);
}

}  // namespace

namespace dai {

const std::string MAGIC_PROTECTED_FLASHING_VALUE = "235539980";
const std::string MAGIC_FACTORY_FLASHING_VALUE = "413424129";
const std::string MAGIC_FACTORY_PROTECTED_FLASHING_VALUE = "868632271";
constexpr int DEVICE_SEARCH_FIRST_TIMEOUT_MS = 30;

const unsigned int DEFAULT_CRASHDUMP_TIMEOUT_MS = 9000;
constexpr std::chrono::milliseconds GATE_SESSION_EXIT_TIMEOUT{5000};
const unsigned int DEFAULT_RPC_READ_TIMEOUT = 10000;
const unsigned int DEFAULT_RPC_WRITE_TIMEOUT = 0;  // 0 means blocking

// local static function
static void getFlashingPermissions(bool& factoryPermissions, bool& protectedPermissions) {
    auto permissionEnv = utility::getEnvAs<std::string>("DEPTHAI_ALLOW_FACTORY_FLASHING", "");
    if(permissionEnv == MAGIC_FACTORY_FLASHING_VALUE) {
        factoryPermissions = true;
        protectedPermissions = false;
    } else if(permissionEnv == MAGIC_PROTECTED_FLASHING_VALUE) {
        factoryPermissions = false;
        protectedPermissions = true;
    } else if(permissionEnv == MAGIC_FACTORY_PROTECTED_FLASHING_VALUE) {
        factoryPermissions = true;
        protectedPermissions = true;
    } else {
        factoryPermissions = false;
        protectedPermissions = false;
    }
}

constexpr std::chrono::seconds DeviceBase::DEFAULT_SEARCH_TIME;
constexpr float DeviceBase::DEFAULT_SYSTEM_INFORMATION_LOGGING_RATE_HZ;
constexpr UsbSpeed DeviceBase::DEFAULT_USB_SPEED;
constexpr std::chrono::milliseconds DeviceBase::DEFAULT_TIMESYNC_PERIOD;
constexpr bool DeviceBase::DEFAULT_TIMESYNC_RANDOM;
constexpr int DeviceBase::DEFAULT_TIMESYNC_NUM_SAMPLES;

std::chrono::milliseconds DeviceBase::getDefaultSearchTime() {
    std::chrono::milliseconds defaultSearchTime = DEFAULT_SEARCH_TIME;
    auto searchTimeStr = utility::getEnvAs<std::string>("DEPTHAI_SEARCH_TIMEOUT", "");

    if(!searchTimeStr.empty()) {
        // Try parsing the string as a number
        try {
            defaultSearchTime = std::chrono::milliseconds{std::stoi(searchTimeStr)};
        } catch(const std::invalid_argument& e) {
            logger::warn("DEPTHAI_SEARCH_TIMEOUT value invalid: {}", e.what());
        }
    }

    return defaultSearchTime;
}

std::tuple<bool, DeviceInfo> DeviceBase::getAnyAvailableDevice(std::chrono::milliseconds timeout) {
    return getAnyAvailableDevice(timeout, nullptr);
}

std::tuple<bool, DeviceInfo> DeviceBase::getAnyAvailableDevice(std::chrono::milliseconds timeout, const std::function<void()>& cb) {
    using namespace std::chrono;
    constexpr auto POOL_SLEEP_TIME = milliseconds(100);

    // First looks for UNBOOTED, then BOOTLOADER, for 'timeout' time
    auto searchStartTime = steady_clock::now();
    bool found = false;
    DeviceInfo deviceInfo;
    std::unordered_map<std::string, DeviceInfo> invalidDevices;
    bool first = true;
    do {
        int timeoutMs = XLINK_DEVICE_DEFAULT_SEARCH_TIMEOUT_MS;
        if(first) {
            timeoutMs = DEVICE_SEARCH_FIRST_TIMEOUT_MS;  // for the first iteraton, have a shorter timeout
            first = false;
        }
        auto devices = XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, false, timeoutMs);
        for(auto searchState : {X_LINK_UNBOOTED, X_LINK_BOOTLOADER, X_LINK_FLASH_BOOTED, X_LINK_GATE, X_LINK_GATE_SETUP, X_LINK_BOOTED}) {
            for(const auto& device : devices) {
                // A booted device is only 'available' over local shared memory (the
                // process runs on the device itself); a booted USB/TCP device is in use
                if(searchState == X_LINK_BOOTED && device.protocol != X_LINK_LOCAL_SHDMEM) {
                    continue;
                }
                if(device.state == searchState) {
                    if(device.status == X_LINK_SUCCESS) {
                        found = true;
                        deviceInfo = device;
                        break;
                    } else {
                        found = false;
                        invalidDevices[device.name] = device;
                    }
                }
            }
            if(found) break;
        }
        if(found) break;

        // Call the callback
        if(cb) cb();

        // If 'timeout' < 'POOL_SLEEP_TIME', use 'timeout' as sleep time and then break
        if(timeout < POOL_SLEEP_TIME) {
            // sleep for 'timeout'
            std::this_thread::sleep_for(timeout);
            break;
        } else {
            std::this_thread::sleep_for(POOL_SLEEP_TIME);  // default pool rate
        }
    } while(steady_clock::now() - searchStartTime < timeout);

    // Check if its an invalid device
    for(const auto& invalidDevice : invalidDevices) {
        const auto& invalidDeviceInfo = invalidDevice.second;
        if(invalidDeviceInfo.status == X_LINK_INSUFFICIENT_PERMISSIONS) {
            logger::warn("Insufficient permissions to communicate with {} device with name \"{}\". Make sure udev rules are set",
                         XLinkDeviceStateToStr(invalidDeviceInfo.state),
                         invalidDeviceInfo.name);
        } else {
            // Warn
            logger::warn(
                "Skipping {} device with name \"{}\" ({})", XLinkDeviceStateToStr(invalidDeviceInfo.state), invalidDeviceInfo.name, invalidDeviceInfo.deviceId);
        }
    }

    // If none were found, try BOOTED
    if(!found) std::tie(found, deviceInfo) = XLinkConnection::getFirstDevice(X_LINK_BOOTED);

    return {found, deviceInfo};
}

// Default overload ('DEFAULT_SEARCH_TIME' timeout)
std::tuple<bool, DeviceInfo> DeviceBase::getAnyAvailableDevice() {
    return getAnyAvailableDevice(getDefaultSearchTime());
}

// static api

// First tries to find UNBOOTED device, then BOOTLOADER device
std::tuple<bool, DeviceInfo> DeviceBase::getFirstAvailableDevice(bool skipInvalidDevice) {
    // Get all connected devices
    auto devices = XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, skipInvalidDevice);
    // Search order - first unbooted, then bootloader and last flash booted
    for(auto searchState : {X_LINK_UNBOOTED, X_LINK_BOOTLOADER, X_LINK_FLASH_BOOTED, X_LINK_GATE, X_LINK_GATE_SETUP}) {
        for(const auto& device : devices) {
            if(device.state == searchState) {
                return {true, device};
            }
        }
    }
    return {false, {}};
}

// Returns all devices which aren't already booted
std::vector<DeviceInfo> DeviceBase::getAllAvailableDevices() {
    std::vector<DeviceInfo> availableDevices;
    auto connectedDevices = XLinkConnection::getAllConnectedDevices();
    for(const auto& d : connectedDevices) {
        if(d.state != X_LINK_BOOTED) availableDevices.push_back(d);
    }
    return availableDevices;
}

// Returns all devices, also the ones that are already booted
std::vector<DeviceInfo> DeviceBase::getAllConnectedDevices() {
    return XLinkConnection::getAllConnectedDevices();
}

// First tries to find UNBOOTED device with deviceId, then BOOTLOADER device with deviceId
std::tuple<bool, DeviceInfo> DeviceBase::getDeviceById(const std::string& deviceId) {
    auto states = {X_LINK_UNBOOTED, X_LINK_BOOTLOADER, X_LINK_GATE, X_LINK_GATE_SETUP};
    bool found;
    DeviceInfo dev;
    for(const auto& state : states) {
        std::tie(found, dev) = XLinkConnection::getDeviceById(deviceId, state);
        if(found) return {true, dev};
    }
    return {false, DeviceInfo()};
}

std::tuple<bool, DeviceInfo> DeviceBase::getDeviceByIdOrName(const std::string& deviceIdOrName) {
    auto states = {X_LINK_UNBOOTED, X_LINK_BOOTLOADER, X_LINK_GATE, X_LINK_GATE_SETUP};
    DeviceInfo dev(deviceIdOrName);
    for(const auto& state : states) {
        dev.state = state;
        deviceDesc_t desc = {};
        auto ret = XLinkConnection::findFirstSuitableDevice(dev, desc);
        if(ret == X_LINK_SUCCESS) {
            if(desc.status == X_LINK_SUCCESS) {
                return {true, DeviceInfo(desc)};
            } else {
                logger::warn("skipping {} device having name \"{}\" (status: {})", XLinkDeviceStateToStr(desc.state), desc.name, XLinkErrorToStr(desc.status));
            }
        }
    }
    return {false, DeviceInfo()};
}

std::optional<bool> DeviceBase::isInSetupMode(const std::string& deviceIdOrName) {
    bool found = false;
    DeviceInfo deviceInfo;
    std::tie(found, deviceInfo) = getDeviceByIdOrName(deviceIdOrName);
    if(!found) {
        return std::nullopt;
    }

    logger::debug("isInSetupMode() resolved device info: {}", deviceInfo.toString());

    return deviceInfo.state == X_LINK_GATE_SETUP;
}

std::vector<std::uint8_t> DeviceBase::getEmbeddedDeviceBinary(bool usb2Mode, OpenVINO::Version version) {
    return Resources::getInstance().getDeviceFirmware(usb2Mode, version);
}

std::vector<std::uint8_t> DeviceBase::getEmbeddedDeviceBinary(const Config& config) {
    return Resources::getInstance().getDeviceFirmware(config);
}

ProfilingData DeviceBase::getGlobalProfilingData() {
    return XLinkConnection::getGlobalProfilingData();
}

HealthCheckMetrics DeviceBase::performHealthCheck(const DeviceInfo& devInfo, const HealthCheckConfig& config) {
    return DeviceHealthCheck::run(devInfo, config);
}

HealthCheckMetrics DeviceBase::performHealthCheck(const DeviceInfo& devInfo, const HealthCheckConfig& config, const std::function<bool()>& shouldStop) {
    return DeviceHealthCheck::run(devInfo, config, shouldStop);
}

/*
std::vector<DeviceInfo> DeviceBase::getAllConnectedDevices(){
    return XLinkConnection::getAllConnectedDevices();
}


std::tuple<bool, DeviceInfo> DeviceBase::getFirstDevice(){
    return XLinkConnection::getFirstAvailableDevice();
}
*/

///////////////////////////////////////////////
// Impl section - use this to hide dependencies
///////////////////////////////////////////////
class DeviceBase::Impl {
   public:
    Impl() = default;

    // Default sink
    std::shared_ptr<spdlog::sinks::stdout_color_sink_mt> stdoutColorSink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    // Device Logger
    DeviceLogger logger{"host", stdoutColorSink};

    std::thread startupNotificationsThread;

    // Telemetry ID of the pipeline started on this device. A copy: telemetry events are sent from
    // device threads, which must not own the pipeline.
    mutable std::mutex activeTelemetryPipelineIdMtx;
    std::string activeTelemetryPipelineId;

    // RPC
    std::mutex rpcMutex;
    std::shared_ptr<XLinkStream> rpcStream;
    std::shared_ptr<nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>> rpcClient;

    void setLogLevel(LogLevel level);
    LogLevel getLogLevel();
    void setPattern(const std::string& pattern);

    /*
     * RPC call with custom timeout. Set timeout to 0 to enable endless wait.
     */
    template <typename... Args>
    auto rpcCall(std::chrono::milliseconds timeout, std::string name, Args&&... args) -> decltype(rpcClient->call(std::string(name),
                                                                                                                  std::forward<Args>(args)...)) {
        ScopedRpcTimeout guard(timeout);
        return rpcCall(std::move(name), std::forward<Args>(args)...);
    }

    /*
     * Default RPC call with timeout set to RPC_READ_TIMEOUT.
     */
    template <typename... Args>
    auto rpcCall(std::string name, Args&&... args) -> decltype(rpcClient->call(std::string(name), std::forward<Args>(args)...)) {
        // ScopedRpcTimeout guard(std::nullopt);
        auto client = std::atomic_load(&rpcClient);
        if(!client) throw std::system_error(std::make_error_code(std::errc::not_connected), "Device already closed or disconnected");
        return detail::callDeviceRpc(*client, name, std::forward<Args>(args)...);
    }

    template <typename Ret, typename... Args>
    Ret rpcCallChecked(std::chrono::milliseconds timeout, std::string name, Args&&... args) {
        auto [ok, err, value] = rpcCall(timeout, name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string, Ret>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
        return value;
    }

    template <typename Ret, typename... Args>
    Ret rpcCallChecked(std::string name, Args&&... args) {
        auto [ok, err, value] = rpcCall(name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string, Ret>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
        return value;
    }

    template <typename... Args>
    void rpcCallCheckedVoid(std::chrono::milliseconds timeout, std::string name, Args&&... args) {
        auto [ok, err] = rpcCall(timeout, name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
    }

    template <typename... Args>
    void rpcCallCheckedVoid(std::string name, Args&&... args) {
        auto [ok, err] = rpcCall(name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
    }
};

void DeviceBase::Impl::setPattern(const std::string& pattern) {
    logger.set_pattern(pattern);
}

void DeviceBase::Impl::setLogLevel(LogLevel level) {
    // Converts LogLevel to spdlog and reconfigures logger level
    auto spdlogLevel = logLevelToSpdlogLevel(level, spdlog::level::warn);
    // Set level for all configured sinks
    logger.set_level(spdlogLevel);
}

LogLevel DeviceBase::Impl::getLogLevel() {
    // Converts spdlog to LogLevel
    return spdlogLevelToLogLevel(logger.level(), LogLevel::WARN);
}

///////////////////////////////////////////////
// END OF Impl section
///////////////////////////////////////////////

void DeviceBase::tryGetDevice() {
    // Searches for any available device for 'default' timeout
    bool found = false;
    std::tie(found, deviceInfo) = getAnyAvailableDevice();

    // If no device found, throw
    if(!found) {
        auto numConnected = getAllAvailableDevices().size();
        if(numConnected > 0) {
            throw std::runtime_error(fmt::format("No available devices ({} connected, but in use)", numConnected));
        } else {
            throw std::runtime_error("No available devices");
        }
    }
}

DeviceBase::DeviceBase(const DeviceInfo& devInfo) : DeviceBase(devInfo, DeviceBase::DEFAULT_USB_SPEED) {}

DeviceBase::DeviceBase(const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed) : deviceInfo(devInfo) {
    init(maxUsbSpeed, "");
}

DeviceBase::DeviceBase(const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd) : deviceInfo(devInfo) {
    Config cfg;

    init2(cfg, pathToCmd, false);
}

DeviceBase::DeviceBase() {
    init();
}

DeviceBase::DeviceBase(std::string nameOrDeviceId) : DeviceBase(dai::DeviceInfo(std::move(nameOrDeviceId))) {}

DeviceBase::DeviceBase(std::string nameOrDeviceId, UsbSpeed maxUsbSpeed) : DeviceBase(dai::DeviceInfo(std::move(nameOrDeviceId)), maxUsbSpeed) {}

DeviceBase::DeviceBase(UsbSpeed maxUsbSpeed) {
    init(maxUsbSpeed);
}

DeviceBase::DeviceBase(const Config& config, const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed) : deviceInfo(devInfo) {
    init(config, maxUsbSpeed, "");
}

DeviceBase::DeviceBase(const Config& config, const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd, bool dumpOnly)
    : deviceInfo(devInfo), dumpOnly(dumpOnly) {
    init2(config, pathToCmd, false);
}

DeviceBase::DeviceBase(const Config& config, const std::filesystem::path& pathToCmd) {
    init(config, pathToCmd);
}

DeviceBase::DeviceBase(const Config& config, UsbSpeed maxUsbSpeed) {
    init(config, maxUsbSpeed);
}

void DeviceBase::init() {
    tryGetDevice();

    Config cfg;
    init2(cfg, "", false);
}

void DeviceBase::init(const std::filesystem::path& pathToCmd) {
    tryGetDevice();

    Config cfg;
    init2(cfg, pathToCmd, false);
}

void DeviceBase::init(UsbSpeed maxUsbSpeed) {
    tryGetDevice();
    init(maxUsbSpeed, "");
}

void DeviceBase::init(const Config& config, UsbSpeed maxUsbSpeed) {
    tryGetDevice();
    init(config, maxUsbSpeed, "");
}

void DeviceBase::init(const Config& config, const std::filesystem::path& pathToCmd) {
    tryGetDevice();
    init2(config, pathToCmd, false);
}

void DeviceBase::init(const Config& config, const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed) {
    deviceInfo = devInfo;
    init(config, maxUsbSpeed, "");
}

void DeviceBase::init(const Config& config, const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd) {
    deviceInfo = devInfo;
    init2(config, pathToCmd, false);
}

DeviceBase::DeviceBase(const Config& config) {
    tryGetDevice();
    init2(config, {}, false);
}

DeviceBase::DeviceBase(const Config& config, const DeviceInfo& devInfo) : deviceInfo(devInfo) {
    init2(config, {}, false);
}

void DeviceBase::close() {
    std::unique_lock<std::mutex> lock(closedMtx);
    if(!closed) {
        if(telemetryLifecycleStarted) {
            // Match the shutdown behavior of the other long-lived XLink threads:
            // request stop now, but only join after closeImpl() closes the
            // connection and unblocks any blocking XLink reads.
            telemetryEventRunning = false;
        }
        closeImpl();
        stopTelemetryLifecycle();
        closed = true;
    }
}

void DeviceBase::telemetryEventLoop() {
    using namespace std::chrono_literals;

    while(telemetryEventRunning) {
        std::shared_ptr<XLinkStream> stream;
        {
            std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
            stream = telemetryEventStream;
        }
        if(!stream) {
            std::this_thread::sleep_for(50ms);
            continue;
        }

        try {
            std::vector<std::uint8_t> data;
            stream->read(data);
            if(!telemetryEventRunning) break;

            try {
                auto payload = nlohmann::json::parse(data.begin(), data.end());
                if(!payload.is_object()) {
                    continue;
                }

                auto eventName = payload.value("event", std::string{});
                auto properties = payload.value("properties", nlohmann::json::object());
                if(!properties.is_object()) {
                    properties = nlohmann::json::object();
                }
                dai::utility::Telemetry::getInstance().event(*this, eventName, std::move(properties));
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Failed to parse telemetry event from device: {}", ex.what());
            }
        } catch(const XLinkReadError& ex) {
            {
                std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
                if(telemetryEventStream == stream) {
                    telemetryEventStream.reset();
                }
            }
            if(ex.status == X_LINK_COMMUNICATION_NOT_OPEN && !telemetryEventRunning) {
                // Expected during shutdown once the XLink connection is closed
                // while the telemetry thread is blocked in a stream read.
                continue;
            }
            if(telemetryEventRunning) {
                pimpl->logger.debug("Telemetry event thread exception caught: {}", ex.what());
            }
        } catch(const std::exception& ex) {
            {
                std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
                if(telemetryEventStream == stream) {
                    telemetryEventStream.reset();
                }
            }
            if(telemetryEventRunning) {
                pimpl->logger.debug("Telemetry event thread exception caught: {}", ex.what());
            }
        }
    }
}

void DeviceBase::startTelemetryLifecycle(bool reconnect) {
    if(reconnect || dumpOnly || telemetryLifecycleStarted || !dai::utility::Telemetry::isTelemetryEnabled()) {
        return;
    }

    telemetryCreatedAt = std::chrono::steady_clock::now();
    try {
        tmpDeviceId = pimpl->rpcCallChecked<std::string>("getAnonymousTelemetryId");
    } catch(const std::exception& ex) {
        pimpl->logger.debug("Failed to get anonymous telemetry id from device: {}", ex.what());
    }
    if(tmpDeviceId.empty()) {
        tmpDeviceId = utility::Telemetry::getTemporaryTelemetryDeviceId(deviceInfo.getDeviceId());
    }
    telemetryLifecycleStarted = true;
    try {
        nlohmann::json properties{
            {"device_model", lowercase(getProductName())},
            {"platform", lowercase(getPlatformAsString())},
            {"protocol", telemetryProtocolName(deviceInfo.protocol)},
            {"protocol_speed", telemetryProtocolSpeed(deviceInfo.protocol, getUsbSpeed())},
            {"standalone", isLoopbackDeviceName(deviceInfo.name) || deviceInfo.protocol == X_LINK_LOCAL_SHDMEM},
        };
        properties["device_os_version"] = getOSVersion();
        dai::utility::Telemetry::getInstance().event(*this, "depthai_device_constructor", std::move(properties));
    } catch(const std::exception& ex) {
        pimpl->logger.debug("Failed to emit device constructor telemetry: {}", ex.what());
    }

    telemetryEventRunning = true;
    telemetryEventThread = std::thread(&DeviceBase::telemetryEventLoop, this);
}

void DeviceBase::stopTelemetryLifecycle() {
    if(!telemetryLifecycleStarted) {
        return;
    }

    telemetryEventRunning = false;
    if(telemetryEventThread.joinable()) {
        telemetryEventThread.join();
    }

    const auto durationMs = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - telemetryCreatedAt).count();
    dai::utility::Telemetry::getInstance().event(*this, "depthai_device_destructor", nlohmann::json{{"duration_ms", durationMs}});
    telemetryLifecycleStarted = false;
}

unsigned int getCrashdumpTimeout(XLinkProtocol_t protocol) {
    // TCP_IP_OR_LOCAL_SHDMEM may ride on TCP - use the longer TCP-class timeout for both;
    // LOCAL_SHDMEM is an explicit local socket and keeps the short USB-class timeout
    std::chrono::milliseconds protocolTimeout =
        ((protocol == X_LINK_TCP_IP || protocol == X_LINK_TCP_IP_OR_LOCAL_SHDMEM) ? device::XLINK_TCP_WATCHDOG_TIMEOUT : device::XLINK_USB_WATCHDOG_TIMEOUT);
    int timeoutMs = utility::getEnvAs<int>("DEPTHAI_CRASHDUMP_TIMEOUT", DEFAULT_CRASHDUMP_TIMEOUT_MS + protocolTimeout.count(), false);
    return timeoutMs;
}

bool isCrashDumpCollectionEnabled() {
    if(utility::getEnvAs<std::string>("DEPTHAI_CRASHDUMP", "", false) == "0") {
        return false;
    }
    return utility::getEnvAs<int>("DEPTHAI_CRASHDUMP_TIMEOUT", 1, false) > 0;
}

void DeviceBase::collectAndLogCrashDump(DeviceBase* device) {
    if(!device) device = this;
    if(!isCrashDumpCollectionEnabled()) {
        device->pimpl->logger.debug("Crash dump collection disabled, skipping automatic crash dump retrieval");
        return;
    }
    auto crashDumpUnique = dai::CrashDumpManager(device).collectCrashDump();
    std::shared_ptr<CrashDump> crashDump = std::move(crashDumpUnique);
    if(crashDump) {
        bool hasPayload = true;
        if(auto* rvc2Dump = dynamic_cast<CrashDumpRVC2*>(crashDump.get())) {
            hasPayload = !rvc2Dump->crashReports.crashReports.empty();
        } else if(auto* rvc4Dump = dynamic_cast<CrashDumpRVC4*>(crashDump.get())) {
            hasPayload = !rvc4Dump->data.empty();
        }

        if(!hasPayload) {
            pimpl->logger.warn("Device crashed, but no crash dump payload could be extracted.");
            return;
        }

        // Retrieval succeeded. Callback or archive failures must not cause this
        // crash dump to be retrieved and delivered again.
        crashDumpHandled.store(true);

        decltype(crashdumpCallback) callbackCopy;

        // Create a copy of the callback function to avoid race conditions
        // (user could set a new callback from within the callback, leading to a deadlock)
        {
            std::unique_lock<std::mutex> l(crashdumpCallbackMtx);
            callbackCopy = crashdumpCallback;
        }

        if(callbackCopy) callbackCopy(crashDump);

        // Only save/upload the crash dump when not explicitly disabled
        auto crashDumpPathStr = utility::getEnvAs<std::string>("DEPTHAI_CRASHDUMP", "", false);
        if(crashDumpPathStr == "0") {
            pimpl->logger.warn("Firmware crashed but DEPTHAI_CRASHDUMP is set to 0, the crash dump will not be saved nor uploaded to the Luxonis servers.");
        } else {
            logCollection::logCrashDump(pipelineSchema, *crashDump, deviceInfo);
        }
    }
}

void DeviceBase::waitForGateAndCollectCrashDump() {
    if(!gate) return;

    gate->waitForSessionEnd();

    try {
        auto gateState = gate->getState();
        crashed = crashed || gateState == DeviceGate::SessionState::CRASHED || gateState == DeviceGate::SessionState::DESTROYED;
    } catch(const std::exception& ex) {
        pimpl->logger.debug("Failed to query gate state after session end: {}", ex.what());
    }

    if(!crashed || crashDumpHandled.load()) return;
    if(!isCrashDumpCollectionEnabled()) {
        return;
    }

    pimpl->logger.warn("FW crashed - trying to get out the crash dump");
    std::this_thread::sleep_for(std::chrono::seconds(5));  // Allow for the generation of the crash dump and the log file
    pimpl->logger.warn("Getting the crash dump out - this can take up to a minute, because it first needs to be compressed.");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(getCrashdumpTimeout(deviceInfo.protocol));
    // A CRASHED session does not guarantee its core dump is available yet. The
    // gate can return 404 while the dump is being generated; do not reconnect
    // and replace the session after a single unsuccessful retrieval.
    do {
        try {
            collectAndLogCrashDump();
        } catch(const std::exception& ex) {
            if(crashDumpHandled.load()) {
                pimpl->logger.warn("Crash dump was retrieved, but callback delivery or archive persistence failed: {}", ex.what());
                return;
            }
            pimpl->logger.debug("Crash dump retrieval attempt failed: {}", ex.what());
        }
        if(crashDumpHandled.load() || !isCrashDumpCollectionEnabled()) return;
        if(std::chrono::steady_clock::now() >= deadline) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    } while(std::chrono::steady_clock::now() < deadline);
    pimpl->logger.warn("Crash dump was not available before the collection timeout");
}

void DeviceBase::waitForRebootAndCollectCrashDump() {
    if(!isCrashDumpCollectionEnabled()) {
        pimpl->logger.debug("Crash dump collection disabled, skipping automatic reboot wait for crash dump retrieval");
        return;
    }
    auto timeout = getCrashdumpTimeout(deviceInfo.protocol);
    auto t1 = std::chrono::steady_clock::now();
    bool gotDump = false;
    bool found = false;
    do {
        DeviceInfo rebootingDeviceInfo;
        std::tie(found, rebootingDeviceInfo) = XLinkConnection::getDeviceById(deviceInfo.getDeviceId(), X_LINK_ANY_STATE, false);
        if(found && (rebootingDeviceInfo.state == X_LINK_UNBOOTED || rebootingDeviceInfo.state == X_LINK_BOOTLOADER)) {
            pimpl->logger.trace("Found rebooting device in {}ns",
                                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - t1).count());
            DeviceBase rebootingDevice(config, rebootingDeviceInfo, firmwarePath, true);
            if(gate) {
                auto gateState = gate->getState();
                crashed = (gateState == DeviceGate::SessionState::CRASHED || gateState == DeviceGate::SessionState::DESTROYED);
            } else {
                crashed = rebootingDevice.hasCrashDump();
            }
            if(crashed && !crashDumpHandled.load()) {
                collectAndLogCrashDump(&rebootingDevice);
            } else {
                pimpl->logger.warn("Device crashed, but no crash dump could be extracted.");
            }
            gotDump = crashDumpHandled.load();
            break;
        }
    } while(!found && std::chrono::steady_clock::now() - t1 < std::chrono::milliseconds(timeout));
    if(!gotDump) {
        pimpl->logger.error("Device likely crashed but did not reboot in time to get the crash dump");
    }
}

unsigned int getRPCReadTimeout() {
    auto currentTimeout = currentRpcTimeout();
    if(currentTimeout) {
        return static_cast<unsigned int>(currentTimeout->count());
    }

    if(!utility::isEnvSet("DEPTHAI_RPC_READ_TIMEOUT") && isDebuggerEnabled()) {
        return 0;
    }

    return utility::getEnvAs<unsigned int>("DEPTHAI_RPC_READ_TIMEOUT", DEFAULT_RPC_READ_TIMEOUT);
}

unsigned int getRPCWriteTimeout() {
    return utility::getEnvAs<unsigned int>("DEPTHAI_RPC_WRITE_TIMEOUT", DEFAULT_RPC_WRITE_TIMEOUT);
}

void DeviceBase::closeImpl() {
    using namespace std::chrono;
    isClosing = true;
    auto t1 = steady_clock::now();
    auto timeout = getCrashdumpTimeout(deviceInfo.protocol);
    bool crashDumpCollectionEnabled = isCrashDumpCollectionEnabled();
    bool shouldGetCrashDump = false;
    // Check if the device is RVC3 - in case it is, crash dump retrieval is done differently
    bool isRvc2 = deviceInfo.platform == X_LINK_MYRIAD_X;
    if(!dumpOnly && isRvc2 && crashDumpCollectionEnabled && !crashDumpHandled.load()) {
        pimpl->logger.debug("Crash dump collection enabled - first try to extract an existing crash dump");
        try {
            crashed = hasCrashDump();
            if(crashed) {
                connection->setRebootOnDestruction(true);
                collectAndLogCrashDump();
            } else {
                bool isRunning = pimpl->rpcCallChecked<bool>("isRunning");
                shouldGetCrashDump = !isRunning;
                connection->setRebootOnDestruction(connection->getRebootOnDestruction() || shouldGetCrashDump);
                pimpl->logger.debug("Shutdown {}", isRunning ? "OK" : "error");
            }
        } catch(const std::exception& ex) {
            pimpl->logger.debug("shutdown call error: {}", ex.what());
            shouldGetCrashDump = true;
        }
    } else if(!dumpOnly && isRvc2) {
        pimpl->logger.debug("Crash dump collection disabled - skipping existing crash dump extraction");
    }

    bool waitForGate = true;
    if(!isRvc2) {
        // Check if the device is still alive and well, if yes, don't wait for gate, crash dump not relevant
        try {
            auto gateState = gate->getState();
            crashed = (gateState == DeviceGate::SessionState::CRASHED || gateState == DeviceGate::SessionState::DESTROYED);
            waitForGate = !pimpl->rpcCallChecked<bool>("isRunning");
            pimpl->logger.debug("Will wait for gate: {}", waitForGate);
        } catch(const std::exception& ex) {
            pimpl->logger.debug("isRunning call error: {}", ex.what());
        }
    }

    // Close connection first; causes Xlink internal calls to unblock semaphore waits and
    // return error codes, which then allows queues to unblock
    // always manage ownership because other threads (e.g. watchdog) are running and need to
    // keep the shared_ptr valid (even if closed). Otherwise leads to using null pointers,
    // invalid memory, etc. which hard crashes main app
    connection->close();

    if(gate && !waitForGate) {
        gate->destroySession();
    }
    {
        std::lock_guard<std::mutex> lock(watchdogMtx);
        watchdogRunning = false;
        watchdogCondVar.notify_all();
    }

    // Stop the monitor thread first: while reconnecting it joins and re-creates the worker
    // threads below itself (rollback of a failed attempt, init2), so they must not be joined
    // concurrently from here. The closed connection and isClosing make it wind down promptly.
    if(monitorThread.joinable() && monitorThread.get_id() != std::this_thread::get_id()) monitorThread.join();

    if(watchdogThread.joinable()) watchdogThread.join();

    // Stop various threads
    timesyncRunning = false;
    loggingRunning = false;
    profilingRunning = false;

    // Then stop timesync
    if(timesyncThread.joinable()) timesyncThread.join();
    // And at the end stop logging thread
    if(loggingThread.joinable()) loggingThread.join();
    // And at the end stop profiling thread
    if(profilingThread.joinable()) profilingThread.join();
    if(pimpl->startupNotificationsThread.joinable()) pimpl->startupNotificationsThread.join();

    // If the device was operated through gate, wait for the session to end
    if(gate && waitForGate) {
        if(crashDumpCollectionEnabled) {
            waitForGateAndCollectCrashDump();
        } else {
            gate->waitForSessionEnd();
        }
    } else if(gate) {
        try {
            if(auto waited = waitForDestroyedSessionExit(*gate, GATE_SESSION_EXIT_TIMEOUT)) {
                pimpl->logger.debug("Destroyed gate session ended after {} ms", waited->count());
            } else {
                pimpl->logger.warn("Destroyed gate session did not end within {} ms", GATE_SESSION_EXIT_TIMEOUT.count());
            }
        } catch(const std::exception& ex) {
            pimpl->logger.debug("Waiting for the destroyed gate session failed: {}", ex.what());
        }
    }

    // Close rpcStream
    pimpl->rpcStream = nullptr;
    std::atomic_store(&pimpl->rpcClient, decltype(pimpl->rpcClient){});
    {
        std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
        telemetryEventStream = nullptr;
    }

    if(!dumpOnly) {
        // Get crash dump if needed
        if(shouldGetCrashDump && crashDumpCollectionEnabled && !crashDumpHandled.load()) {
            pimpl->logger.debug("Getting crash dump...");
            waitForRebootAndCollectCrashDump();
        } else if(shouldGetCrashDump && !crashDumpHandled.load()) {
            pimpl->logger.warn("Device crashed. Crash dump retrieval disabled.");
        } else if(timeout == 0) {
            pimpl->logger.debug("Crash dump collection disabled, skip device reconnection");
        }

        pimpl->logger.debug("Device closed, {}", duration_cast<milliseconds>(steady_clock::now() - t1).count());
    }
}

void DeviceBase::setMaxReconnectionAttempts(int maxAttempts, std::function<void(ReconnectionStatus)> callback) {
    maxReconnectionAttempts = maxAttempts;
    reconnectionCallback = std::move(callback);
}

// This function is thread-unsafe. The idea of "isClosed" is ephemerial and
// is invalidated during the return by value and continues to degrade in
// validity to the caller
bool DeviceBase::isClosed() const {
    std::unique_lock<std::mutex> lock(closedMtx);
    return closed || !watchdogRunning;
}

bool DeviceBase::hasCrashed() const {
    return crashed;  // buffered value
}

DeviceBase::~DeviceBase() {
    DeviceBase::close();
}

void DeviceBase::tryStartPipeline(const Pipeline& pipeline) {
    try {
        if(!startPipeline(pipeline)) {
            throw std::runtime_error("Couldn't start the pipeline");
        }
    } catch(const std::exception&) {
        // close device (cleanup)
        close();
        // Rethrow original exception
        throw;
    }
}

void DeviceBase::init(UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg;
    // Specify usb speed
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, false);
}
void DeviceBase::init(const Pipeline& pipeline, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg = pipeline.getDeviceConfig();
    // Modify usb speed
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, true);
}
void DeviceBase::init(const Config& config, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg = config;
    // Modify usb speed
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, {});
}

void DeviceBase::init2(Config cfg, const std::filesystem::path& pathToMvcmd, bool hasPipeline, bool reconnect) {
    // Initialize depthai library if not already
    if(!dumpOnly) initialize();

    // Save previous state in case of a reconnection attempt
    PrevInfo prev;
    prev.deviceInfo = deviceInfo;
    prev.cfg = cfg;
    prev.pathToMvcmd = std::filesystem::path(pathToMvcmd);
    prev.hasPipeline = hasPipeline;

    // Specify cfg
    config = cfg;
    firmwarePath = pathToMvcmd;
    crashDumpHandled.store(false);

    // Apply nonExclusiveMode
    config.board.nonExclusiveMode = config.nonExclusiveMode;

    // Apply device specific logger level
    {
        auto deviceLogLevel = config.logLevel.value_or(spdlogLevelToLogLevel(logger::get_level()));
        setLogOutputLevel(config.outputLogLevel.value_or(deviceLogLevel));
    }

    // Specify expected running mode
    XLinkDeviceState_t expectedBootState = X_LINK_BOOTED;
    if(config.nonExclusiveMode) {
        expectedBootState = X_LINK_BOOTED_NON_EXCLUSIVE;
    }

    // If deviceInfo isn't fully specified (eg ANY_STATE, etc...), try finding it first
    if(deviceInfo.state == X_LINK_ANY_STATE || deviceInfo.protocol == X_LINK_ANY_PROTOCOL) {
        auto timeout = getDefaultSearchTime();
        auto startSearchTime = std::chrono::steady_clock::now();
        constexpr auto SEARCH_INTERVAL = std::chrono::milliseconds(100);

        deviceDesc_t foundDesc;
        XLinkError_t ret = X_LINK_DEVICE_NOT_FOUND;
        do {
            // A name-only DeviceInfo inferred as TCP_IP (dotted quad) is retried as a USB port
            // path on every pass when no network device answers - see findFirstSuitableDevice
            ret = XLinkConnection::findFirstSuitableDevice(deviceInfo, foundDesc);
            if(ret == X_LINK_SUCCESS) {
                pimpl->logger.trace("Found device by given DeviceInfo: {}", deviceInfo.toString());
                break;
            }
            if(timeout < SEARCH_INTERVAL) {
                std::this_thread::sleep_for(timeout);
                break;
            } else {
                std::this_thread::sleep_for(SEARCH_INTERVAL);
            }
        } while(std::chrono::steady_clock::now() - startSearchTime < timeout);

        if(ret == X_LINK_SUCCESS) {
            {
                std::lock_guard<std::mutex> lock(deviceInfoMtx);
                deviceInfo = DeviceInfo(foundDesc);
            }
            pimpl->logger.debug("Found an actual device by given DeviceInfo: {}", deviceInfo.toString());
        } else {
            {
                std::lock_guard<std::mutex> lock(deviceInfoMtx);
                deviceInfo.state = X_LINK_ANY_STATE;
            }
            pimpl->logger.error("Searched, but no actual device found by given DeviceInfo: {}", deviceInfo.toString());
        }
    }

    if(hasPipeline) {
        pimpl->logger.debug("Device - pipeline serialized, OpenVINO version: {}", OpenVINO::getVersionName(config.version));
    } else {
        pimpl->logger.debug("Device - OpenVINO version: {}", OpenVINO::getVersionName(config.version));
    }

    // Set logging pattern of device (device id + shared pattern)
    pimpl->setPattern(fmt::format("[{}] [{}] {}", deviceInfo.deviceId, deviceInfo.name, LOG_DEFAULT_PATTERN));

    // Check if WD env var is set
    std::chrono::milliseconds watchdogTimeout = device::XLINK_USB_WATCHDOG_TIMEOUT;
    if(deviceInfo.protocol == X_LINK_TCP_IP || deviceInfo.protocol == X_LINK_TCP_IP_OR_LOCAL_SHDMEM) {
        // TCP-backed protocols get the longer timeout; X_LINK_LOCAL_SHDMEM explicitly
        // keeps the short USB-class timeout (local socket, no network jitter)
        watchdogTimeout = device::XLINK_TCP_WATCHDOG_TIMEOUT;
    }
    auto watchdogMsStr = utility::getEnvAs<std::string>("DEPTHAI_WATCHDOG", "");
    if(watchdogMsStr.empty() && isDebuggerEnabled()) {
        watchdogMsStr = "0";
    }
    if(!watchdogMsStr.empty()) {
        // Try parsing the string as a number
        try {
            std::chrono::milliseconds watchdog{std::stoi(watchdogMsStr)};
            config.board.watchdogTimeoutMs = static_cast<uint32_t>(watchdog.count());
            watchdogTimeout = watchdog;
            if(watchdogTimeout.count() == 0) {
                pimpl->logger.warn("Watchdog disabled! In case of unclean exit, the device needs reset or power-cycle for next run", watchdogTimeout);
            } else {
                pimpl->logger.warn("Using a custom watchdog value of {}", watchdogTimeout);
            }
        } catch(const std::invalid_argument& e) {
            pimpl->logger.warn("DEPTHAI_WATCHDOG value invalid: {}", e.what());
        }
    }

    auto watchdogInitMsStr = utility::getEnvAs<std::string>("DEPTHAI_WATCHDOG_INITIAL_DELAY", "");
    if(!watchdogInitMsStr.empty()) {
        // Try parsing the string as a number
        try {
            std::chrono::milliseconds watchdog{std::stoi(watchdogInitMsStr)};
            config.board.watchdogInitialDelayMs = static_cast<uint32_t>(watchdog.count());
            pimpl->logger.warn("Watchdog initial delay set to {}", watchdog);
        } catch(const std::invalid_argument& e) {
            pimpl->logger.warn("DEPTHAI_WATCHDOG_INITIAL_DELAY value invalid: {}", e.what());
        }
    }

    auto deviceDebugStr = utility::getEnvAs<std::string>("DEPTHAI_DEBUG", "");
    if(!deviceDebugStr.empty()) {
        // Try parsing the string as a number
        try {
            int deviceDebug{std::stoi(deviceDebugStr)};
            config.board.logDevicePrints = deviceDebug;
        } catch(const std::invalid_argument& e) {
            pimpl->logger.warn("DEPTHAI_DEBUG value invalid: {}, should be a number (non-zero to enable)", e.what());
        }
    }

    // Get embedded mvcmd or external with applied config
    if(getLogOutputLevel() <= LogLevel::DEBUG) {
        nlohmann::json jBoardConfig = config.board;
        pimpl->logger.debug("Device - BoardConfig: {} \nlibnop:{}", jBoardConfig.dump(), spdlog::to_hex(utility::serialize(config.board)));
    }

    // Init device (if bootloader, handle correctly - issue USB boot command)
    if(deviceInfo.state == X_LINK_UNBOOTED) {
        // Unbooted device found, boot and connect with XLinkConnection constructor
        std::vector<std::uint8_t> fwWithConfig = Resources::getInstance().getDeviceFirmware(config, pathToMvcmd);
        connection = std::make_shared<XLinkConnection>(deviceInfo, fwWithConfig);
    } else if(deviceInfo.state == X_LINK_BOOTLOADER || deviceInfo.state == X_LINK_FLASH_BOOTED) {
        std::vector<std::uint8_t> fwWithConfig = Resources::getInstance().getDeviceFirmware(config, pathToMvcmd);
        // Scope so DeviceBootloader is disconnected
        {
            DeviceBootloader bl(deviceInfo);
            auto version = bl.getVersion();
            // Save DeviceBootloader version, to be able to retrieve later optionally
            bootloaderVersion = version;

            // If version is >= 0.0.12 then boot directly, otherwise jump to USB ROM bootloader
            // Check if version is recent enough for this operation
            if(version >= DeviceBootloader::Version(0, 0, 12)) {
                using namespace std::chrono;
                // Boot the given FW
                auto t1 = steady_clock::now();
                bl.bootMemory(fwWithConfig);
                auto t2 = steady_clock::now();
                pimpl->logger.debug("Booting FW with Bootloader. Version {}, Time taken: {}", version.toString(), duration_cast<milliseconds>(t2 - t1));

                // After that the state will be expectedBootState
                deviceInfo.state = expectedBootState;
            } else {
                // Boot into USB ROM BOOTLOADER
                bl.bootUsbRomBootloader();
                pimpl->logger.debug("Booting FW by jumping to USB ROM Bootloader first. Bootloader Version {}", version.toString());

                // After that the state will be UNBOOTED
                {
                    std::lock_guard<std::mutex> lock(deviceInfoMtx);
                    deviceInfo.state = X_LINK_UNBOOTED;
                }
            }
        }

        // Boot and connect with XLinkConnection constructor
        connection = std::make_shared<XLinkConnection>(deviceInfo, fwWithConfig, expectedBootState);

    } else if(deviceInfo.state == X_LINK_BOOTED) {
        // Connect without booting
        std::vector<std::uint8_t> fwWithConfig = Resources::getInstance().getDeviceFirmware(config, pathToMvcmd);
        connection = std::make_shared<XLinkConnection>(deviceInfo, fwWithConfig);
    } else if(deviceInfo.state == X_LINK_GATE || deviceInfo.state == X_LINK_GATE_BOOTED || deviceInfo.state == X_LINK_GATE_SETUP) {
        // Boot FW using DeviceGate then connect directly
        gate = std::make_unique<DeviceGate>(deviceInfo);

        // Get version for debug
        if(spdlog::get_level() <= spdlog::level::debug) {
            auto info = gate->getAllVersion();
            spdlog::debug("OS version: {}, Gate version: {}", info.os, info.gate);
        }

        // Create and start session
        // TODO Tie create and start session together. Split for now, since in some cases starting the session works, even if creating failed.
        std::string createError;
        if(!gate->createSession()) {
            createError = gate->getLastError();
            spdlog::error("Could not create the session on gate!");
        }

        if(!gate->startSession()) {
            std::string reason = gate->getLastError();
            if(!createError.empty()) reason = createError + "; " + reason;
            throw std::runtime_error(
                fmt::format("Device '{}' is reachable, but its gate could not start the DepthAI firmware session ({}). ", deviceInfo.name, reason));
        }
        // Connect with XLinkConnection (skip checking if booted)
        connection = std::make_shared<XLinkConnection>(deviceInfo, X_LINK_ANY_STATE);
    } else {
        throw std::runtime_error("Cannot find any device with given deviceInfo");
    }

    {
        std::lock_guard<std::mutex> lock(deviceInfoMtx);
        deviceInfo.state = expectedBootState;
        deviceInfo.protocol = connection->getDeviceInfo().protocol;
    }

    // prepare rpc for both attached and host controlled mode
    pimpl->rpcStream = std::make_shared<XLinkStream>(connection, device::XLINK_CHANNEL_MAIN_RPC, device::XLINK_USB_BUFFER_MAX_SIZE);
    {
        std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
        telemetryEventStream = std::make_shared<XLinkStream>(connection, device::XLINK_CHANNEL_TELEMETRY, device::XLINK_USB_BUFFER_MAX_SIZE);
    }
    auto rpcStream = pimpl->rpcStream;

    auto rpcClient = std::make_shared<nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>>([this, rpcStream](nanorpc::core::type::buffer request) {
        // Lock for time of the RPC call, to not mix the responses between calling threads.
        // Note: might cause issues on Windows on incorrect shutdown. To be investigated
        std::unique_lock<std::mutex> lock(pimpl->rpcMutex);

        // Log the request data
        if(getLogOutputLevel() == LogLevel::TRACE) {
            pimpl->logger.trace("RPC: {}", nlohmann::json::from_msgpack(request).dump());
        }

        bool writeTimedOut = false;
        try {
            // Send request to device
            auto writeTimeout = getRPCWriteTimeout();
            if(writeTimeout > 0) {
                auto success = rpcStream->write(std::move(request), std::chrono::milliseconds(writeTimeout));
                if(!success) {
                    writeTimedOut = true;
                    throw std::runtime_error("RPC write timed out in " + std::to_string(writeTimeout) + "ms");
                }
            } else {
                rpcStream->write(std::move(request));
            }
            // Receive response back
            // Send to nanorpc to parse
            auto timeout = getRPCReadTimeout();
            if(timeout > 0) {
                return rpcStream->read(std::chrono::milliseconds(timeout));
            }
            logger::trace("Endless wait for RPC client.");
            return rpcStream->read();  // endless wait
        } catch(const std::exception& e) {
            // If any exception is thrown, log it and rethrow
            pimpl->logger.debug("RPC error: {}", e.what());
            // A write timeout does not mean that the link dropped
            if(writeTimedOut) {
                throw std::system_error(std::make_error_code(std::errc::timed_out), e.what());
            }
            throw std::system_error(std::make_error_code(std::errc::io_error), "Device already closed or disconnected");
        }
    });
    std::atomic_store(&pimpl->rpcClient, std::move(rpcClient));

    // prepare watchdog thread, which will keep device alive
    // separate stream so it doesn't miss between potentially long RPC calls
    // Only create the thread if watchdog is enabled
    if(watchdogTimeout > std::chrono::milliseconds(0)) {
        // Specify "last" ping time (5s in the future, for some grace time)
        {
            std::unique_lock<std::mutex> lock(lastWatchdogPingTimeMtx);
            lastWatchdogPingTime = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        }

        // Start watchdog thread for device
        watchdogThread = std::thread([this, watchdogTimeout]() {
            try {
                XLinkStream stream(connection, device::XLINK_CHANNEL_WATCHDOG, 128);
                std::vector<uint8_t> watchdogKeepalive = {0, 0, 0, 0};
                while(watchdogRunning) {
                    stream.write(watchdogKeepalive);
                    {
                        std::unique_lock<std::mutex> lock(lastWatchdogPingTimeMtx);
                        lastWatchdogPingTime = std::chrono::steady_clock::now();
                    }
                    std::unique_lock<std::mutex> lock(watchdogMtx);
                    // Calculate the dynamic sleep time based on protocol
                    auto sleepDuration = (deviceInfo.protocol == X_LINK_TCP_IP || deviceInfo.protocol == X_LINK_TCP_IP_OR_LOCAL_SHDMEM) ? watchdogTimeout / 4
                                                                                                                                        : watchdogTimeout / 2;
                    watchdogCondVar.wait_for(lock, sleepDuration, [this]() { return !watchdogRunning; });
                }
            } catch(const std::exception& ex) {
                // ignore
                pimpl->logger.debug("Watchdog thread exception caught: {}", ex.what());
            }

            // Watchdog ended. Useful for checking disconnects
            watchdogRunning = false;
        });

        // Start monitor thread for host - makes sure that device is responding to pings, otherwise it disconnects
        if(!reconnect) monitorThread = std::thread(&DeviceBase::monitorCallback, this, watchdogTimeout, prev);
    } else {
        // Still set watchdogRunning explictitly
        // as it indicates device not being closed
        watchdogRunning = true;
    }

    if(!dumpOnly) {
        // Below can throw - make sure to gracefully exit threads
        try {
            auto level = spdlogLevelToLogLevel(logger::get_level());
            setLogLevel(config.logLevel.value_or(level));

            if(config.dangerousIrPowerOverride) {
                if(getPlatform() != Platform::RVC2) throw std::invalid_argument("dangerousIrPowerOverride is only supported on RVC2");
                pimpl->rpcCallCheckedVoid("enableDangerousIrPowerOverride");
                pimpl->logger.warn("DANGEROUS: IR dot/flood shared power budget disabled. Full power can cause power instability and device crashes.");
            }

            // Sets system inforation logging rate. By default 1s
            setSystemInformationLoggingRate(DEFAULT_SYSTEM_INFORMATION_LOGGING_RATE_HZ);
            hasMockedFeatures = false;  // Handle reconnection case
            mockCameraFeatures(utility::getEnvAs<std::string>("DEPTHAI_REPLAY", ""));
        } catch(const std::exception&) {
            // Close device (cleanup). On a reconnection attempt the caller (monitor thread)
            // rolls back and retries instead: close() would mark the device closed for good
            // and join the monitor thread from itself.
            if(!reconnect) close();
            // Rethrow original exception
            throw;
        }

        // prepare timesync thread, which will keep device synchronized
        timesyncThread = std::thread([this]() {
            using namespace std::chrono;

            try {
                XLinkStream stream(connection, device::XLINK_CHANNEL_TIMESYNC, 128);
                while(timesyncRunning) {
                    // Block
                    XLinkTimespec timestamp;
                    stream.read(timestamp);

                    // Write timestamp back
                    stream.write(&timestamp, sizeof(timestamp));
                }
            } catch(const std::exception& ex) {
                // ignore
                pimpl->logger.debug("Timesync thread exception caught: {}", ex.what());
            }

            timesyncRunning = false;
        });

        // prepare logging thread, which will log device messages
        loggingThread = std::thread([this]() {
            using namespace std::chrono;
            std::vector<LogMessage> messages;
            try {
                XLinkStream stream(connection, device::XLINK_CHANNEL_LOG, 128);
                while(loggingRunning) {
                    // Block
                    auto log = stream.read();

                    try {
                        // Deserialize incoming messages
                        utility::deserialize(log, messages);

                        pimpl->logger.trace("Log vector decoded, size: {}", messages.size());

                        // log the messages in incremental order (0 -> size-1)
                        for(const auto& msg : messages) {
                            pimpl->logger.logMessage(msg);
                        }

                        // Log to callbacks
                        {
                            // lock mtx to callback map (shared)
                            std::unique_lock<std::mutex> l(logCallbackMapMtx);
                            for(const auto& msg : messages) {
                                for(const auto& kv : logCallbackMap) {
                                    const auto& cb = kv.second;
                                    // If available, callback with msg
                                    if(cb) cb(msg);
                                }
                            }
                        }

                    } catch(const nlohmann::json::exception& ex) {
                        pimpl->logger.error("Exception while parsing or calling callbacks for log message from device: {}", ex.what());
                    }
                }
            } catch(const std::exception& ex) {
                // ignore exception from logging
                pimpl->logger.debug("Log thread exception caught: {}", ex.what());
            }

            loggingRunning = false;
        });

        if(utility::getEnvAs<std::string>("DEPTHAI_PROFILING", "") == "1") {
            // prepare profiling thread, which will log device messages
            profilingThread = std::thread([this]() {
                using namespace std::chrono;
                try {
                    ProfilingData lastData = {};
                    // TODO(themarpe) - expose
                    float rate = 1.0f;
                    while(profilingRunning) {
                        ProfilingData data = getProfilingData();
                        long long w = data.numBytesWritten - lastData.numBytesWritten;
                        long long r = data.numBytesRead - lastData.numBytesRead;
                        w = static_cast<long long>(w / rate);
                        r = static_cast<long long>(r / rate);

                        lastData = data;

                        pimpl->logger.debug("Profiling write speed: {:.2f} MiB/s, read speed: {:.2f} MiB/s, total written: {:.2f} MiB, read: {:.2f} MiB",
                                            w / 1024.0f / 1024.0f,
                                            r / 1024.0f / 1024.0f,
                                            data.numBytesWritten / 1024.0f / 1024.0f,
                                            data.numBytesRead / 1024.0f / 1024.0f);

                        std::this_thread::sleep_for(duration<float>(1) / rate);
                    }
                } catch(const std::exception& ex) {
                    // ignore exception from logging
                    pimpl->logger.debug("Profiling thread exception caught: {}", ex.what());
                }

                profilingRunning = false;
            });
        }
        if(!isCrashDumpCollectionEnabled()) {
            pimpl->rpcCallCheckedVoid("enableCrashDump", false);
        } else {
            pimpl->rpcCallCheckedVoid("enableCrashDump", true);
        }

        // Below can throw - make sure to gracefully exit threads
        try {
            // Starts and waits for initial timesync
            setTimesync(DEFAULT_TIMESYNC_PERIOD, DEFAULT_TIMESYNC_NUM_SAMPLES, DEFAULT_TIMESYNC_RANDOM);
            pimpl->rpcCallCheckedVoid("onInit");

            const auto connectionInfo = connection->getDeviceInfo();
            if(connectionInfo.protocol == X_LINK_TCP_IP && !isLoopbackDeviceName(connectionInfo.name)) {
                try {
                    const auto speedMbps = pimpl->rpcCallChecked<int>("getEthernetLinkSpeed", connectionInfo.name);
                    pimpl->logger.trace("Ethernet link speed is {} Mbit/s", speedMbps);
                    if(speedMbps > 0 && speedMbps <= 100) {
                        pimpl->logger.warn(
                            "Ethernet link speed is {} Mbit/s (100 Mbit/s or below). Large transfers may cause delays and disconnect the device. "
                            "Check the Ethernet cable and switch port.",
                            speedMbps);
                    }
                } catch(const std::exception& ex) {
                    pimpl->logger.warn("Could not determine Ethernet link speed: {}", ex.what());
                }
            }
            startTelemetryLifecycle(reconnect);
        } catch(const std::exception&) {
            // Close device (cleanup). On a reconnection attempt the caller (monitor thread)
            // rolls back and retries instead: close() would mark the device closed for good
            // and join the monitor thread from itself.
            if(!reconnect) close();
            // Rethrow original exception
            throw;
        }

        // Handle startup notifications
#ifdef DEPTHAI_ENABLE_CURL
        if(!reconnect) {
            try {
                const auto disableNotificationsEnv = utility::getEnvAs<std::string>("DEPTHAI_DISABLE_STARTUP_NOTIFICATIONS", "");
                if(disableNotificationsEnv != "1" && disableNotificationsEnv != "true") {
                    pimpl->startupNotificationsThread = std::thread([this, platform = getPlatform(), protocol = getProtocol()]() {
                        try {
                            if(isClosing) return;
                            // getOSVersion() locks closedMtx, which close() holds while joining this thread.
                            const auto osVersion = pimpl->rpcCallChecked<std::string>("getOSVersion");
                            if(isClosing) return;
                            const auto deviceSKU = getProductName();
                            if(isClosing) return;
                            utility::printStartupNotifications(build::VERSION, platform, protocol, osVersion, deviceSKU, &isClosing);
                        } catch(const std::exception& ex) {
                            if(!isClosing) {
                                pimpl->logger.debug("Startup notification print failed: {}", ex.what());
                            }
                        }
                    });
                }
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Startup notification print failed: {}", ex.what());
            }
        }
#endif
    }
}

void DeviceBase::monitorCallback(std::chrono::milliseconds watchdogTimeout, const PrevInfo& prev) {
    try {
        while(true) {
            while(watchdogRunning) {
                // Ping with a period half of that of the watchdog timeout
                std::unique_lock<std::mutex> lock(watchdogMtx);
                watchdogCondVar.wait_for(lock, watchdogTimeout, [this]() { return !watchdogRunning; });
                // Check if wd was pinged in the specified watchdogTimeout time.
                decltype(lastWatchdogPingTime) prevPingTime;
                {
                    std::unique_lock<std::mutex> lock(lastWatchdogPingTimeMtx);
                    prevPingTime = lastWatchdogPingTime;
                }
                // Recheck if watchdogRunning wasn't already closed and close if more than twice of WD passed
                if(watchdogRunning && std::chrono::steady_clock::now() - prevPingTime > watchdogTimeout * 2) {
                    pimpl->logger.warn(
                        "Monitor thread (device: {} [{}]) - ping was missed, closing the device connection", deviceInfo.deviceId, deviceInfo.name);
                    // ping was missed, reset the device
                    watchdogRunning = false;
                } else if(!watchdogRunning && !isClosing)
                    pimpl->logger.warn("Monitor thread (device: {} [{}]) - Watchdog stopped, closing device connection", deviceInfo.deviceId, deviceInfo.name);
            }
            connection->close();
            // The watchdog stopped: either a missed ping (above), the watchdog writer
            // failing, or a deliberate close. The first two are a device loss.
            if(!isClosing) {
                notifyPipelineDeviceState(DeviceState::DISCONNECTED);
            }
            if(isClosing) {
                // Device was closed on purpose - it is gone for good from the pipeline's
                // point of view; the pipeline idles this device's streams and decides
                // whether to stop (last/fatal device)
                notifyPipelineDeviceState(DeviceState::FAILED);
                return;
            }
            if(maxReconnectionAttempts == 0) {
                if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECT_FAILED);
                break;
            }
            auto reconnectionTimeoutMs = 10000;
            auto timeoutStr = utility::getEnvAs<std::string>("DEPTHAI_RECONNECT_TIMEOUT", "", false);
            if(!timeoutStr.empty()) {
                try {
                    reconnectionTimeoutMs = std::stoi(timeoutStr);
                    if(reconnectionTimeoutMs <= 0) {
                        pimpl->logger.info("Reconnection timeout set to 0, reconnection disabled");
                    }
                } catch(const std::invalid_argument& e) {
                    pimpl->logger.warn("DEPTHAI_RECONNECT_TIMEOUT value invalid: {}, should be a number (non-zero to enable)", e.what());
                }
            }

            if(reconnectionTimeoutMs <= 0) {
                if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECT_FAILED);
            }
            // reconnection attempt
            // stop other threads
            if(watchdogThread.joinable()) watchdogThread.join();
            timesyncRunning = false;
            loggingRunning = false;
            profilingRunning = false;
            if(timesyncThread.joinable()) timesyncThread.join();
            if(loggingThread.joinable()) loggingThread.join();
            if(profilingThread.joinable()) profilingThread.join();
            if(gate) {
                waitForGateAndCollectCrashDump();
                if(reconnectionTimeoutMs <= 0) {
                    break;
                }
            } else if(reconnectionTimeoutMs <= 0) {
                // For non-gate devices (RVC2), wait for the rebooting device and collect crash dump.
                waitForRebootAndCollectCrashDump();
                break;
            }

            // get timeout (in seconds)
            std::chrono::milliseconds reconnectTimeout(reconnectionTimeoutMs);

            pimpl->logger.warn("Closed connection\n");
            // Reconnect. prev.deviceInfo is the descriptor the device was constructed from (an
            // IP, a name, or nothing at all) - its id was only filled in by the search inside
            // init2, so take the identity of the lost device from the live descriptor first.
            const std::string lostDeviceId = getDeviceInfo().getDeviceId();
            // Every attempt starts from the construction-time descriptor (init2 mutates it),
            // pinned to the lost device's id so the search cannot pick up another device
            auto restoreDeviceInfo = [this, &prev, &lostDeviceId]() {
                std::lock_guard<std::mutex> lock(deviceInfoMtx);
                deviceInfo = prev.deviceInfo;
                if(deviceInfo.deviceId.empty()) deviceInfo.deviceId = lostDeviceId;
            };
            restoreDeviceInfo();
            watchdogRunning = true;
            timesyncRunning = true;
            loggingRunning = true;
            profilingRunning = true;
            int attempts = 0;
            pimpl->logger.warn("Attempting to reconnect. Timeout is {}\n", reconnectTimeout);
            auto reconnected = false;
            // Wait for this specific device to reappear. A search for any available
            // device is wrong in a multi-device pipeline: the healthy devices satisfy
            // it immediately while the lost one is still rebooting.
            auto waitForLostDevice = [this, &lostDeviceId](std::chrono::milliseconds timeout) -> bool {
                auto waitStart = std::chrono::steady_clock::now();
                do {
                    // Abort promptly when the device is being closed (close() joins this thread)
                    if(isClosing) return false;
                    if(lostDeviceId.empty()) {
                        // No id to wait for (e.g. a transport that reports none) - poll for any
                        // available device in short slices so a close() is still honoured promptly
                        if(std::get<0>(getAnyAvailableDevice(std::chrono::milliseconds(500)))) return true;
                    } else {
                        if(std::get<0>(XLinkConnection::getDeviceById(lostDeviceId, X_LINK_ANY_STATE, false))) return true;
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                } while(std::chrono::steady_clock::now() - waitStart < timeout);
                return false;
            };
            // Roll back a failed attempt so the next one starts from a clean state. init2 may
            // throw after it has started the watchdog/timesync/logging threads; assigning a new
            // std::thread over a still-joinable one would terminate the process.
            auto rollbackAttempt = [this](const DeviceGate* gateBefore) {
                if(connection) connection->close();
                {
                    std::lock_guard<std::mutex> lock(watchdogMtx);
                    watchdogRunning = false;
                    watchdogCondVar.notify_all();
                }
                timesyncRunning = false;
                loggingRunning = false;
                profilingRunning = false;
                if(watchdogThread.joinable()) watchdogThread.join();
                if(timesyncThread.joinable()) timesyncThread.join();
                if(loggingThread.joinable()) loggingThread.join();
                if(profilingThread.joinable()) profilingThread.join();
                if(gate && gate.get() != gateBefore) {
                    // The failed attempt started a gate session - end it so the device is not
                    // left busy for the next attempt (the object stays, init2 replaces it)
                    try {
                        gate->destroySession();
                    } catch(const std::exception& ex) {
                        pimpl->logger.debug("Gate session cleanup after a failed reconnection attempt failed: {}", ex.what());
                    }
                }
                watchdogRunning = true;
                timesyncRunning = true;
                loggingRunning = true;
                profilingRunning = true;
            };
            for(attempts = 0; attempts < maxReconnectionAttempts; attempts++) {
                if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECTING);
                notifyPipelineDeviceState(DeviceState::RECONNECTING);
                restoreDeviceInfo();
                if(waitForLostDevice(reconnectTimeout)) {
                    if(isClosing) {
                        break;
                    }
                    auto shared = pipelinePtr.lock();
                    const DeviceGate* gateBefore = gate.get();
                    try {
                        init2(prev.cfg, prev.pathToMvcmd, prev.hasPipeline, true);
                        if(isCrashDumpCollectionEnabled()) {
                            crashed = hasCrashDump();
                            if(crashed && !crashDumpHandled.load()) {
                                collectAndLogCrashDump();
                            }
                            // Finish crash dump bookkeeping before exposing the recovered connection:
                            // a reconnection callback can immediately crash or disconnect the device again.
                            const bool hasPendingCrashDump = hasCrashDump();
                            crashed = hasPendingCrashDump;
                            if(!hasPendingCrashDump) {
                                crashDumpHandled.store(false);
                            }
                        }
                        if(shared) shared->resetConnections(this);
                        reconnected = true;
                        break;
                    } catch(const std::exception& ex) {
                        // One failed attempt (e.g. device seen but not connectable yet)
                        // must not abort the remaining attempts
                        pimpl->logger.warn("Reconnection attempt failed: {}", ex.what());
                        rollbackAttempt(gateBefore);
                    }
                }
                pimpl->logger.warn("Reconnection unsuccessful, trying again. Attempts left: {}\n", maxReconnectionAttempts - attempts - 1);
            }
            if(!reconnected) {
                if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECT_FAILED);
                pimpl->logger.warn("Reconnection unsuccessful, closing the device\n");
                break;
            }
            if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECTED);
            notifyPipelineDeviceState(DeviceState::RUNNING);
            pimpl->logger.warn("Reconnection successful\n");
        }
    } catch(const std::exception& ex) {
        pimpl->logger.info("Monitor thread exception caught: {}", ex.what());
    }
    notifyPipelineDeviceState(DeviceState::FAILED);
}

void DeviceBase::notifyPipelineDeviceState(DeviceState state) {
    pipelineDeviceState = state;
    auto pipeline = pipelinePtr.lock();
    if(pipeline) {
        pipeline->onDeviceStateChanged(this, state);
    }
}

std::string DeviceBase::getMxId() {
    return pimpl->rpcCallChecked<std::string>("getMxId");
}

std::string DeviceBase::getDeviceId() {
    return pimpl->rpcCallChecked<std::string>("getMxId");
}

std::string DeviceBase::getTemporaryTelemetryDeviceId() const {
    if(!tmpDeviceId.empty()) {
        return tmpDeviceId;
    }
    return utility::Telemetry::getTemporaryTelemetryDeviceId(getDeviceInfo().getDeviceId());
}

std::optional<std::string> DeviceBase::getActiveTelemetryPipelineId() const {
    std::lock_guard<std::mutex> lock(pimpl->activeTelemetryPipelineIdMtx);
    if(pimpl->activeTelemetryPipelineId.empty()) {
        return std::nullopt;
    }
    return pimpl->activeTelemetryPipelineId;
}

void DeviceBase::setActiveTelemetryPipelineId(std::string telemetryPipelineId) {
    std::lock_guard<std::mutex> lock(pimpl->activeTelemetryPipelineIdMtx);
    pimpl->activeTelemetryPipelineId = std::move(telemetryPipelineId);
}

std::vector<CameraBoardSocket> DeviceBase::getConnectedCameras() {
    return pimpl->rpcCallChecked<std::vector<CameraBoardSocket>>("getConnectedCameras");
}

std::vector<CameraBoardSocket> DeviceBase::getConnectedCameras(CameraSensorType type) {
    std::vector<CameraBoardSocket> sockets;
    for(const auto& features : getConnectedCameraFeatures()) {
        if(std::find(features.supportedTypes.begin(), features.supportedTypes.end(), type) != features.supportedTypes.end()) {
            sockets.push_back(features.socket);
        }
    }
    return sockets;
}

std::vector<StereoPair> DeviceBase::getAvailableStereoPairs() {
    return getStereoPairs();
}

std::vector<ConnectionInterface> DeviceBase::getConnectionInterfaces() {
    return pimpl->rpcCallChecked<std::vector<ConnectionInterface>>("getConnectionInterfaces");
}

std::vector<CameraFeatures> DeviceBase::getConnectedCameraFeatures() {
    return pimpl->rpcCallChecked<std::vector<CameraFeatures>>("getConnectedCameraFeatures");
}

std::vector<StereoPair> DeviceBase::getStereoPairs() {
    std::vector<StereoPair> stereoPairs;
    dai::CalibrationHandler calibrationHandler;

    try {
        calibrationHandler = getCalibration();
        if(calibrationHandler.getEepromData().cameraData.empty()) {
            throw std::runtime_error("No camera data found.");
        }
    } catch(const std::exception&) {
        try {
            calibrationHandler = readFactoryCalibration();
        } catch(const std::exception&) {
            pimpl->logger.info("No calibration found.");
            return stereoPairs;
        }
    }
    try {  // if there are no intrinsics / extrinsics stored this can failed
        stereoPairs = detail::StereoPairCalculator::find(calibrationHandler, getConnectedCameraFeatures());
    } catch(const std::exception&) {
        pimpl->logger.warn("No stereo pairs found: check calibration.");
    }

    return stereoPairs;
}

std::unordered_map<CameraBoardSocket, std::string> DeviceBase::getCameraSensorNames() {
    return pimpl->rpcCallChecked<std::unordered_map<CameraBoardSocket, std::string>>("getCameraSensorNames");
}

std::string DeviceBase::getConnectedIMU() {
    isClosed();
    return pimpl->rpcCallChecked<std::string>("getConnectedIMU");
}

void DeviceBase::crashDevice() {
    isClosed();
    // Check that the protective ENV variable is set
    if(utility::getEnvAs<std::string>("DEPTHAI_CRASH_DEVICE", "") != "1") {
        pimpl->logger.error("Crashing the device is disabled. Set DEPTHAI_CRASH_DEVICE=1 to enable.");
        return;
    }
    try {
        pimpl->rpcCallCheckedVoid("crashDevice");
    } catch(const std::system_error& ex) {
        pimpl->logger.debug("Crash device threw an exception: {} (expected)", ex.what());
    }
}

std::tuple<bool, std::string> DeviceBase::setExternalFrameSyncRole(ExternalFrameSyncRole role) {
    return pimpl->rpcCallChecked<std::tuple<bool, std::string>>("setExternalFrameSyncRole", role);
}

ExternalFrameSyncRole DeviceBase::getExternalFrameSyncRole() {
    return pimpl->rpcCallChecked<ExternalFrameSyncRole>("getExternalFrameSyncRole");
}

std::tuple<bool, std::string> DeviceBase::setExternalStrobeRelativeLimits(float min, float max) {
    return pimpl->rpcCallChecked<std::tuple<bool, std::string>>("setExternalStrobeRelativeLimits", min, max);
}

void DeviceBase::setExternalStrobeEnable(bool enable) {
    pimpl->rpcCallCheckedVoid("setExternalStrobeEnable", enable);
}

void DeviceBase::setExternalStrobeEnable(dai::CameraBoardSocket exposureMasterSocket) {
    pimpl->rpcCallCheckedVoid("setExternalStrobeEnableExposureMaster", exposureMasterSocket);
}

dai::Version DeviceBase::getIMUFirmwareVersion() {
    isClosed();
    std::string versionStr = pimpl->rpcCallChecked<std::string>("getIMUFirmwareVersion");
    try {
        dai::Version version = dai::Version(versionStr);
        return version;
    } catch(const std::exception& ex) {
        dai::Version version = dai::Version(0, 0, 0);
        return version;
    }
}

dai::Version DeviceBase::getEmbeddedIMUFirmwareVersion() {
    isClosed();
    std::string versionStr = pimpl->rpcCallChecked<std::string>("getEmbeddedIMUFirmwareVersion");
    try {
        dai::Version version = dai::Version(versionStr);
        return version;
    } catch(const std::exception& ex) {
        dai::Version version = dai::Version(0, 0, 0);
        return version;
    }
}

bool DeviceBase::startIMUFirmwareUpdate(bool forceUpdate) {
    isClosed();
    return pimpl->rpcCallChecked<bool>("startIMUFirmwareUpdate", forceUpdate);
}

std::tuple<bool, float> DeviceBase::getIMUFirmwareUpdateStatus() {
    isClosed();
    return pimpl->rpcCallChecked<std::tuple<bool, float>>("getIMUFirmwareUpdateStatus");
}

// Convenience functions for querying current system information
MemoryInfo DeviceBase::getDdrMemoryUsage() {
    return pimpl->rpcCallChecked<MemoryInfo>("getDdrUsage");
}

MemoryInfo DeviceBase::getCmxMemoryUsage() {
    return pimpl->rpcCallChecked<MemoryInfo>("getCmxUsage");
}

MemoryInfo DeviceBase::getLeonCssHeapUsage() {
    return pimpl->rpcCallChecked<MemoryInfo>("getLeonCssHeapUsage");
}

MemoryInfo DeviceBase::getLeonMssHeapUsage() {
    return pimpl->rpcCallChecked<MemoryInfo>("getLeonMssHeapUsage");
}

ChipTemperature DeviceBase::getChipTemperature() {
    return pimpl->rpcCallChecked<ChipTemperature>("getChipTemperature");
}

CpuUsage DeviceBase::getLeonCssCpuUsage() {
    return pimpl->rpcCallChecked<CpuUsage>("getLeonCssCpuUsage");
}

CpuUsage DeviceBase::getLeonMssCpuUsage() {
    return pimpl->rpcCallChecked<CpuUsage>("getLeonMssCpuUsage");
}

int64_t DeviceBase::getProcessMemoryUsage() {
    return pimpl->rpcCallChecked<int64_t>("getProcessMemoryUsage");
}

UsbSpeed DeviceBase::getUsbSpeed() {
    return pimpl->rpcCallChecked<UsbSpeed>("getUsbSpeed");
}

bool DeviceBase::isNeuralDepthSupported() {
    return pimpl->rpcCallChecked<bool>("isNeuralDepthSupported");
}

bool DeviceBase::hasGPU() {
    if(getPlatform() != Platform::RVC4) return false;
    return pimpl->rpcCallChecked<bool>("hasGPU");
}

bool DeviceBase::isGpuStereoSupported() {
    return hasGPU();
}

std::vector<DeviceModelZoo> DeviceBase::getSupportedDeviceModels() {
    return pimpl->rpcCallChecked<std::vector<DeviceModelZoo>>("getSupportedDeviceModels");
}

std::optional<Version> DeviceBase::getBootloaderVersion() {
    return bootloaderVersion;
}

std::string DeviceBase::getOSVersion() {
    isClosed();
    return pimpl->rpcCallChecked<std::string>("getOSVersion");
}

bool DeviceBase::isPipelineRunning() {
    return pimpl->rpcCallChecked<bool>("isPipelineRunning");
}

void DeviceBase::setLogLevel(LogLevel level) {
    pimpl->rpcCallCheckedVoid("setLogLevel", level);
}

void DeviceBase::setNodeLogLevel(int64_t id, LogLevel level) {
    pimpl->rpcCallCheckedVoid("setNodeLogLevel", id, level);
}

LogLevel DeviceBase::getLogLevel() {
    return pimpl->rpcCallChecked<LogLevel>("getLogLevel");
}

LogLevel DeviceBase::getNodeLogLevel(int64_t id) {
    return pimpl->rpcCallChecked<LogLevel>("getNodeLogLevel", id);
}

void DeviceBase::setProperties(const DeviceProperties& properties) {
    pimpl->rpcCall("setProperties", properties);
}

DeviceProperties DeviceBase::getProperties() {
    return pimpl->rpcCall("getProperties").as<DeviceProperties>();
}

void DeviceBase::setCameraTuningBlob(const std::string& uri, uint32_t size) {
    pimpl->rpcCall("setCameraTuningBlob", uri, size);
}

void DeviceBase::setCameraSocketTuningBlobs(const std::unordered_map<CameraBoardSocket, std::pair<std::string, uint32_t>>& blobs) {
    pimpl->rpcCall("setCameraSocketTuningBlobs", blobs);
}

void DeviceBase::setCameraSocketTuningBlob(CameraBoardSocket socket, const std::string& uri, uint32_t size) {
    setCameraSocketTuningBlobs({{socket, {uri, size}}});
}

void DeviceBase::setXLinkChunkSize(int sizeBytes) {
    pimpl->rpcCallCheckedVoid("setXLinkChunkSize", sizeBytes);
}

int DeviceBase::getXLinkChunkSize() {
    return pimpl->rpcCallChecked<int>("getXLinkChunkSize");
}

int DeviceBase::getEthernetLinkSpeed() {
    return pimpl->rpcCallChecked<int>("getEthernetLinkSpeed", std::string{});
}

int DeviceBase::getEthernetLinkDuplex() {
    return pimpl->rpcCall("getEthernetLinkDuplex").as<int>();
}

int64_t DeviceBase::getEmmcMemorySize() {
    return pimpl->rpcCallChecked<int64_t>("getEmmcMemorySize");
}

void DeviceBase::setSippBufferSize(int sizeBytes) {
    pimpl->rpcCall("setSippBufferSize", sizeBytes);
}

void DeviceBase::setSippDmaBufferSize(int sizeBytes) {
    pimpl->rpcCall("setSippDmaBufferSize", sizeBytes);
}

void DeviceBase::setXLinkRateLimit(int maxRateBytesPerSecond, int burstSize, int waitUs) {
    pimpl->rpcCall("setXLinkRateLimit", maxRateBytesPerSecond, burstSize, waitUs);
}

DeviceInfo DeviceBase::getDeviceInfo() const {
    std::lock_guard<std::mutex> lock(deviceInfoMtx);
    return deviceInfo;
}

DeviceState DeviceBase::getDeviceState() const {
    return pipelineDeviceState.load();
}

std::string DeviceBase::getProductName() {
    EepromData eepromFactory = readFactoryCalibrationOrDefault().getEepromData();
    EepromData eeprom = readCalibrationOrDefault().getEepromData();
    return utility::parseProductName(eeprom, eepromFactory);
}

std::string DeviceBase::getDeviceName() {
    EepromData eepromFactory = readFactoryCalibrationOrDefault().getEepromData();
    EepromData eeprom = readCalibrationOrDefault().getEepromData();
    return utility::parseDeviceName(eeprom, eepromFactory);
}

void DeviceBase::setLogOutputLevel(LogLevel level) {
    pimpl->setLogLevel(level);
}

LogLevel DeviceBase::getLogOutputLevel() {
    return pimpl->getLogLevel();
}

bool DeviceBase::setIrLaserDotProjectorIntensity(float intensity, int mask) {
    auto success = pimpl->rpcCallChecked<bool>("setIrLaserDotProjectorBrightness", intensity, mask, true);
    dai::utility::Telemetry::getInstance().event(*this, "depthai_ir_intensity", nlohmann::json{{"value", intensity}});
    return success;
}

bool DeviceBase::setIrFloodLightIntensity(float intensity, int mask) {
    auto success = pimpl->rpcCallChecked<bool>("setIrFloodLightBrightness", intensity, mask, true);
    dai::utility::Telemetry::getInstance().event(*this, "depthai_flood_intensity", nlohmann::json{{"value", intensity}});
    return success;
}

std::vector<std::tuple<std::string, int, int>> DeviceBase::getIrDrivers() {
    return pimpl->rpcCallChecked<std::vector<std::tuple<std::string, int, int>>>("getIrDrivers");
}

std::unique_ptr<CrashDump> DeviceBase::getState() {
    if(getPlatform() != Platform::RVC2) {
        throw std::runtime_error("getState is currently supported only on RVC2");
    }

    auto state = CrashDumpManager(this).collectCrashDump(false);
    auto* rvc2State = dynamic_cast<CrashDumpRVC2*>(state.get());
    if(!rvc2State) {
        throw std::runtime_error("Failed to retrieve RVC2 state");
    }

    rvc2State->crashReports = pimpl->rpcCall("getState").as<CrashDumpRVC2::CrashReportCollection>();
    // There is a small chance retrieving the state may hang,
    // so it's not auto-cleared in the same call,
    // allowing to be returned as a crashdump in the next run
    try {
        pimpl->rpcCall("clearCrashDump");
    } catch(const std::exception& ex) {
        pimpl->logger.warn("Failed to clear crash dump after getState(): {}", ex.what());
    }
    return state;
}

std::unique_ptr<CrashDump> DeviceBase::getCrashDump(bool clearCrashDump) {
    return CrashDumpManager(this).collectCrashDump(clearCrashDump);
}

CrashDumpRVC2::CrashReportCollection DeviceBase::getCrashReportCollectionRVC2(bool clear) {
    return pimpl->rpcCall("getCrashDump", clear).as<CrashDumpRVC2::CrashReportCollection>();
}

bool DeviceBase::hasCrashDump() {
    return pimpl->rpcCallChecked<bool>("hasCrashDump");
}

ProfilingData DeviceBase::getProfilingData() {
    return connection->getProfilingData();
}

int DeviceBase::addLogCallback(const std::function<void(LogMessage)>& callback) {
    // Lock first
    std::unique_lock<std::mutex> l(logCallbackMapMtx);

    // Get unique id
    int id = uniqueCallbackId++;

    // assign callback
    logCallbackMap[id] = callback;

    // return id assigned to the callback
    return id;
}

bool DeviceBase::removeLogCallback(int callbackId) {
    // Lock first
    std::unique_lock<std::mutex> l(logCallbackMapMtx);

    // If callback with id 'callbackId' doesn't exists, return false
    if(logCallbackMap.count(callbackId) == 0) return false;

    // Otherwise erase and return true
    logCallbackMap.erase(callbackId);
    return true;
}

void DeviceBase::registerCrashdumpCallback(std::function<void(std::shared_ptr<CrashDump>)> callback) {
    if(!isCrashDumpCollectionEnabled()) {
        throw std::runtime_error(
            "Automatic crash dump collection is disabled. Enable it by setting DEPTHAI_CRASHDUMP to a directory/default value and DEPTHAI_CRASHDUMP_TIMEOUT to "
            "a non-zero value.");
    }
    std::unique_lock<std::mutex> l(crashdumpCallbackMtx);
    crashdumpCallback = std::move(callback);
}

void DeviceBase::removeCrashdumpCallback() {
    std::unique_lock<std::mutex> l(crashdumpCallbackMtx);
    crashdumpCallback = nullptr;
}

void DeviceBase::setTimesync(std::chrono::milliseconds period, int numSamples, bool random) {
    if(period < std::chrono::milliseconds(10)) {
        throw std::invalid_argument("Period must be greater or equal than 10ms");
    }

    using namespace std::chrono;
    pimpl->rpcCallCheckedVoid("setTimesync", duration_cast<milliseconds>(period).count(), numSamples, random);
}

void DeviceBase::setTimesync(bool enable) {
    if(enable) {
        setTimesync(DEFAULT_TIMESYNC_PERIOD, DEFAULT_TIMESYNC_NUM_SAMPLES, DEFAULT_TIMESYNC_RANDOM);
    } else {
        setTimesync(std::chrono::milliseconds(1000), 0, false);
    }
}

void DeviceBase::setSystemInformationLoggingRate(float rateHz) {
    pimpl->rpcCallCheckedVoid("setSystemInformationLoggingRate", rateHz);
}

float DeviceBase::getSystemInformationLoggingRate() {
    return pimpl->rpcCallChecked<float>("getSystemInformationLoggingRate");
}

bool DeviceBase::isEepromAvailable() {
    return pimpl->rpcCallChecked<bool>("isEepromAvailable", CameraBoardSocket::AUTO);
}

bool DeviceBase::isCBAEepromAvailable(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);
    return pimpl->rpcCallChecked<bool>("isEepromAvailable", camSocket);
}

bool DeviceBase::isCalibrationAvailable() {
    return pimpl->rpcCallChecked<bool>("isCalibrationAvailable");
}

bool DeviceBase::tryFlashCalibration(const CalibrationHandler& calibrationDataHandler) {
    try {
        flashCalibration(calibrationDataHandler);
    } catch(const EepromError& e) {
        pimpl->logger.error("Failed to flash calibration: {}", e.what());
        return false;
    }
    return true;
}

bool DeviceBase::tryFlashCBACalibration(const CBACalibrationHandler& calibrationDataHandler, CameraBoardSocket camSocket) {
    if(!validateCBACalibrationData(calibrationDataHandler)) {
        return false;
    }

    try {
        flashCBACalibration(calibrationDataHandler, camSocket);
    } catch(const EepromError& e) {
        pimpl->logger.error("Failed to flash calibration: {}", e.what());
        return false;
    }
    return true;
}

void DeviceBase::flashCalibration(const CalibrationHandler& calibrationDataHandler) {
    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Flashing calibration. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(
        "storeToEeprom", calibrationDataHandler.getEepromData(), factoryPermissions, protectedPermissions, CameraBoardSocket::AUTO);

    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::flashCBACalibration(const CBACalibrationHandler& calibrationDataHandler, CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);
    if(!validateCBACalibrationData(calibrationDataHandler)) {
        throw std::runtime_error("CBA calibration data must contain exactly one CameraBoardSocket::CBA cameraData entry.");
    }

    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Flashing calibration. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    /* if(!calibrationDataHandler.validateCameraArray()) {
        throw std::runtime_error("Failed to validate the extrinsics connection. Enable debug mode for more information.");
    } */

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(
        "storeToEeprom", calibrationDataHandler.getEepromData(), factoryPermissions, protectedPermissions, camSocket);

    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::setCalibration(const std::optional<EepromData>& eepromData) {
    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCall("setCalibration", eepromData).as<std::tuple<bool, std::string>>();
    if(!success) {
        throw std::runtime_error(errorMsg);
    }
}

void DeviceBase::setCalibration(const CalibrationHandler& calibrationDataHandler) {
    setCalibration(calibrationDataHandler.getEepromData());
}

void DeviceBase::setMultiDeviceCalibration(const std::optional<std::vector<MultiDeviceExtrinsics>>& graph) {
    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCall("setMultiDeviceCalibration", graph).as<std::tuple<bool, std::string>>();
    if(!success) {
        throw std::runtime_error(errorMsg);
    }
}

std::shared_ptr<CalibrationHandler> DeviceBase::tryGetCalibration() {
    try {
        bool success;
        std::string errorMsg;
        dai::EepromData eepromData;
        std::tie(success, errorMsg, eepromData) = pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("getCalibration");
        if(!success) return nullptr;
        return std::make_shared<CalibrationHandler>(eepromData);
    } catch(const std::exception& ex) {
        pimpl->logger.debug("tryGetCalibration failed: {}", ex.what());
        return nullptr;
    }
}

CalibrationHandler DeviceBase::getCalibration() {
    bool success;
    std::string errorMsg;
    dai::EepromData eepromData;
    std::tie(success, errorMsg, eepromData) = pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("getCalibration");
    if(!success) {
        throw EepromError(errorMsg);
    }
    return CalibrationHandler(eepromData);
}

CalibrationHandler DeviceBase::readCalibration() {
    dai::EepromData eepromData{};
    try {
        return readCalibration2();
    } catch(const EepromError&) {
        // ignore - use default
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readCBACalibration(CameraBoardSocket camSocket) {
    try {
        return readCBACalibration2(camSocket);
    } catch(const EepromError&) {
        // ignore - use default
    }
    return CBACalibrationHandler();
}

CalibrationHandler DeviceBase::readCalibration2() {
    bool success;
    std::string errorMsg;
    dai::EepromData eepromData;
    std::tie(success, errorMsg, eepromData) = pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("readFromEeprom", CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readCBACalibration2(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);

    bool success;
    std::string errorMsg;
    dai::EepromData eepromData;
    std::tie(success, errorMsg, eepromData) = pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("readFromEeprom", camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return CBACalibrationHandler(eepromData);
}

CalibrationHandler DeviceBase::readCalibrationOrDefault() {
    return readCalibration();
}

CBACalibrationHandler DeviceBase::readCBACalibrationOrDefault(CameraBoardSocket camSocket) {
    return readCBACalibration(camSocket);
}

void DeviceBase::flashFactoryCalibration(const CalibrationHandler& calibrationDataHandler) {
    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Flashing factory calibration. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    if(!factoryPermissions) {
        throw std::runtime_error("Calling factory API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(
        "storeToEepromFactory", calibrationDataHandler.getEepromData(), factoryPermissions, protectedPermissions, CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::flashFactoryCBACalibration(const CBACalibrationHandler& calibrationDataHandler, CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);
    if(!validateCBACalibrationData(calibrationDataHandler)) {
        throw std::runtime_error("CBA calibration data must contain exactly one CameraBoardSocket::CBA cameraData entry.");
    }

    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Flashing factory calibration. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    if(!factoryPermissions) {
        throw std::runtime_error("Calling factory API is not allowed in current configuration");
    }

    /* if(!calibrationDataHandler.validateCameraArray()) {
        throw std::runtime_error("Failed to validate the extrinsics connection. Enable debug mode for more information.");
    } */

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(
        "storeToEepromFactory", calibrationDataHandler.getEepromData(), factoryPermissions, protectedPermissions, camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

CalibrationHandler DeviceBase::readFactoryCalibration() {
    bool success;
    std::string errorMsg;
    dai::EepromData eepromData;
    std::tie(success, errorMsg, eepromData) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("readFromEepromFactory", CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readFactoryCBACalibration(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);

    bool success;
    std::string errorMsg;
    dai::EepromData eepromData;
    std::tie(success, errorMsg, eepromData) = pimpl->rpcCallChecked<std::tuple<bool, std::string, dai::EepromData>>("readFromEepromFactory", camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return CBACalibrationHandler(eepromData);
}
CalibrationHandler DeviceBase::readFactoryCalibrationOrDefault() {
    dai::EepromData eepromData{};
    try {
        return readFactoryCalibration();
    } catch(const EepromError&) {
        // ignore - use default
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readFactoryCBACalibrationOrDefault(CameraBoardSocket camSocket) {
    try {
        return readFactoryCBACalibration(camSocket);
    } catch(const EepromError&) {
        // ignore - use default
    }
    return CBACalibrationHandler();
}

void DeviceBase::factoryResetCalibration() {
    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromFactoryReset", CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::factoryResetCBACalibration(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromFactoryReset", camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

std::vector<std::uint8_t> DeviceBase::readCalibrationRaw() {
    bool success;
    std::string errorMsg;
    std::vector<uint8_t> eepromDataRaw;
    std::tie(success, errorMsg, eepromDataRaw) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string, std::vector<uint8_t>>>("readFromEepromRaw", CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return eepromDataRaw;
}

std::vector<std::uint8_t> DeviceBase::readCcmEepromRaw(CameraBoardSocket socket, int size, int offset) {
    if(size < 0) {
        throw std::runtime_error("size must be non-negative");
    }
    if(offset < 0) {
        throw std::runtime_error("offset must be non-negative");
    }
    bool success;
    std::string errorMsg;
    std::vector<uint8_t> eepromDataRaw;
    std::tie(success, errorMsg, eepromDataRaw) =
        pimpl->rpcCall("readCcmEepromRaw", socket, size, offset).as<std::tuple<bool, std::string, std::vector<uint8_t>>>();
    if(!success) {
        throw EepromError(errorMsg);
    }
    return eepromDataRaw;
}

void DeviceBase::writeCcmEepromRaw(CameraBoardSocket socket, std::vector<uint8_t> data, int offset) {
    if(offset < 0) {
        throw std::runtime_error("offset must be non-negative");
    }
    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug(
        "Writing CCM EEPROM contents on socket {}. Factory permissions {}, Protected permissions {}", socket, factoryPermissions, protectedPermissions);

    if(!protectedPermissions || !factoryPermissions) {
        throw std::runtime_error("Calling factory API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) =
        pimpl->rpcCall("writeCcmEepromRaw", protectedPermissions, factoryPermissions, socket, data, offset).as<std::tuple<bool, std::string>>();
    if(!success) {
        throw EepromError(errorMsg);
    }
}

std::vector<std::uint8_t> DeviceBase::readFactoryCalibrationRaw() {
    bool success;
    std::string errorMsg;
    std::vector<uint8_t> eepromDataRaw;
    std::tie(success, errorMsg, eepromDataRaw) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string, std::vector<uint8_t>>>("readFromEepromFactoryRaw", CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
    return eepromDataRaw;
}

void DeviceBase::flashEepromClear() {
    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Clearing User EEPROM contents. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    if(!protectedPermissions) {
        throw std::runtime_error("Calling EEPROM clear API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromClear", protectedPermissions, factoryPermissions, CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::flashCBAEepromClear(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);

    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Clearing User EEPROM contents. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    if(!protectedPermissions) {
        throw std::runtime_error("Calling EEPROM clear API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromClear", protectedPermissions, factoryPermissions, camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::flashFactoryEepromClear() {
    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Clearing Factory EEPROM contents. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

    if(!protectedPermissions || !factoryPermissions) {
        throw std::runtime_error("Calling factory EEPROM clear API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromFactoryClear", protectedPermissions, factoryPermissions, CameraBoardSocket::AUTO);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::flashFactoryCBAEepromClear(CameraBoardSocket camSocket) {
    camSocket = validatePhysicalCBASocket(camSocket);

    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug(
        "Clearing Factory EEPROM contents on socket {}. Factory permissions {}, Protected permissions {}", camSocket, factoryPermissions, protectedPermissions);
    if(!protectedPermissions || !factoryPermissions) {
        throw std::runtime_error("Calling factory EEPROM clear API is not allowed in current configuration");
    }

    bool success;
    std::string errorMsg;
    std::tie(success, errorMsg) =
        pimpl->rpcCallChecked<std::tuple<bool, std::string>>("eepromFactoryClear", protectedPermissions, factoryPermissions, camSocket);
    if(!success) {
        throw EepromError(errorMsg);
    }
}

void DeviceBase::overrideCameraFeatures(const std::vector<CameraFeatures>& features, const std::string& imu) {
    pimpl->rpcCall("overrideCameraFeatures", features, imu);
}

bool DeviceBase::startPipeline(const Pipeline& pipeline) {
    // first check if pipeline is not already running
    if(isPipelineRunning()) {
        throw std::runtime_error("Pipeline is already running");
    }

    return startPipelineImpl(pipeline);
}

bool DeviceBase::startPipelineImpl(const Pipeline& pipeline) {
    // Serialize the pipeline
    PipelineSchema schema;
    Assets assets;
    std::vector<std::uint8_t> assetStorage;
    // Filter by the stable host-side identifier - must match the deviceId stamped
    // into NodeObjInfo by PipelineImpl::getPipelineSchema (no RPC on either side)
    pipeline.impl()->serialize(schema, assets, assetStorage, DEFAULT_SERIALIZATION_TYPE, deviceInfo.getDeviceId());

    // if debug or lower
    if(getLogOutputLevel() <= LogLevel::DEBUG) {
        nlohmann::json jSchema = schema;
        pimpl->logger.debug("Schema dump: {}", jSchema.dump());
        nlohmann::json jAssets = assets;
        pimpl->logger.debug("Asset map dump: {}", jAssets.dump());
    }

    // Load pipelineDesc, assets, and asset storage
    logger::trace("Setting pipeline schema.");
    try {
        // pimpl->rpcCallCheckedVoid("setPipelineSchema", schema);
        pimpl->rpcCallCheckedVoid("setPipelineSchema", schema);
    } catch(const std::exception& e) {
        logger::error("Exception during setting pipeline schema: {}", e.what());
        throw;
        return false;
    }

    // Transfer storage != empty
    if(!assetStorage.empty()) {
        logger::trace("Setting assets.");
        try {
            pimpl->rpcCallCheckedVoid("setAssets", assets);
        } catch(const std::exception& e) {
            logger::error("Exception during setting assets: {}", e.what());
            throw;
            return false;
        }

        // Transfer the whole assetStorage in a separate thread
        const std::string streamAssetStorage = "__stream_asset_storage";
        // An exception that leaves a std::thread calls std::terminate, so the writer
        // stores it here and the calling thread rethrows it after join
        std::exception_ptr writeError;
        std::thread t1([this, &streamAssetStorage, &assetStorage, &writeError]() {
            try {
                XLinkStream stream(connection, streamAssetStorage, device::XLINK_USB_BUFFER_MAX_SIZE);
                int64_t offset = 0;
                do {
                    int64_t toTransfer = std::min(static_cast<int64_t>(device::XLINK_USB_BUFFER_MAX_SIZE), static_cast<int64_t>(assetStorage.size() - offset));
                    stream.write(&assetStorage[offset], toTransfer);
                    offset += toTransfer;
                } while(offset < static_cast<int64_t>(assetStorage.size()));
            } catch(const std::exception& e) {
                logger::debug("Asset storage write failed: {}", e.what());
                writeError = std::current_exception();
            } catch(...) {
                writeError = std::current_exception();
            }
        });

        logger::trace("Transfering assets of size {} with no timeout.", assetStorage.size());
        try {
            pimpl->rpcCallCheckedVoid(std::chrono::milliseconds(0), "readAssetStorageFromXLink", streamAssetStorage, assetStorage.size());
        } catch(const std::system_error& e) {
            if(t1.joinable()) {
                t1.join();
            }
            logger::debug("Asset storage transfer RPC failed: {}", e.what());
            // The RPC transport reports a dropped link as io_error; a timeout or a closed device is not a lost connection
            auto deviceId = getDeviceInfo().getDeviceId();
            auto sizeMiB = assetStorage.size() / (1024.0 * 1024.0);
            std::string msg;
            if(e.code() == std::errc::io_error) {
                msg =
                    fmt::format("Connection to device {} was lost during the asset storage transfer ({:.1f} MiB). Pipeline start aborted.", deviceId, sizeMiB);
            } else {
                msg = fmt::format("Asset storage transfer to device {} failed ({:.1f} MiB): {}. Pipeline start aborted.", deviceId, sizeMiB, e.what());
            }
            logger::error("{}", msg);
            throw std::runtime_error(msg);
        } catch(const std::exception& e) {
            if(t1.joinable()) {
                t1.join();
            }
            logger::error("Exception during asset transfer: {}", e.what());
            throw;
            return false;
        }
        t1.join();
        if(writeError) std::rethrow_exception(writeError);
    }

    // // print assets on device side for test
    // pimpl->rpcCallCheckedVoid("printAssets");

    this->pipelineSchema = schema;  // Save the schema so it can be saved alongside the crashdump

    bool success = false;
    std::string errorMsg;

    // Initialize the device (External frame sync slaves need to lock onto the signal first)
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(std::chrono::seconds(60), "waitForDeviceReady");

    if(!success) {
        throw std::runtime_error("Device " + getDeviceId() + " not ready: " + errorMsg);
    }

    // Build and start the pipeline
    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>("buildPipeline");
    if(success) {
        pimpl->rpcCallCheckedVoid("startPipeline");
    } else {
        throw std::runtime_error("Device " + getDeviceId() + " error: " + errorMsg);
        return false;
    }

    return true;
}

void DeviceBase::mockCameraFeatures(const std::filesystem::path& replayPath) {
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    if(!replayPath.empty() && !hasMockedFeatures) hasMockedFeatures = utility::mockCameraFeatures(*this, replayPath);
#else
    (void)replayPath;
#endif
}

Platform DeviceBase::getPlatform() const {
    auto platform = getDeviceInfo().platform;
    switch(platform) {
        case X_LINK_MYRIAD_X:
            return Platform::RVC2;
        case X_LINK_RVC3:
            return Platform::RVC3;
        case X_LINK_RVC4:
            return Platform::RVC4;
        case X_LINK_ANY_PLATFORM:
        case X_LINK_MYRIAD_2:
        default:
            throw std::runtime_error("Unknown platform");
    }
}

std::string DeviceBase::getPlatformAsString() const {
    return platform2string(this->getPlatform());
}

XLinkProtocol_t DeviceBase::getProtocol() const {
    return getDeviceInfo().protocol;
}

namespace {

void requireRecordingStore(const DeviceBase& device) {
    if(device.getDeviceInfo().platform != X_LINK_RVC4) {
        throw std::runtime_error("Recording store is not supported");
    }
}

void requireReplayCache(const DeviceBase& device) {
    if(device.getDeviceInfo().platform != X_LINK_RVC4) {
        throw std::runtime_error("Replay cache is not supported");
    }
}

bool rejectedStorePath(const std::string& relative) {
    const std::filesystem::path path(relative);
    if(path.is_absolute()) return true;
    for(const auto& part : path) {
        if(part == "..") return true;
    }
    return false;
}

}  // namespace

std::vector<RecordingInfo> DeviceBase::listRecordings() {
    requireRecordingStore(*this);
    // name, sizeBytes, createdMs, complete, absolutePath. RecordingStoreDevice::Row uses the same order.
    using Row = std::tuple<std::string, std::uint64_t, std::int64_t, bool, std::string>;
    const auto rows = pimpl->rpcCallChecked<std::vector<Row>>("recordStoreList");
    std::vector<RecordingInfo> recordings;
    recordings.reserve(rows.size());
    for(const auto& row : rows) {
        RecordingInfo info;
        info.name = std::get<0>(row);
        info.sizeBytes = std::get<1>(row);
        info.createdMs = std::get<2>(row);
        info.complete = std::get<3>(row);
        info.absolutePath = std::get<4>(row);
        recordings.push_back(std::move(info));
    }
    return recordings;
}

void DeviceBase::downloadRecording(const std::string& name, const std::filesystem::path& hostDir) {
    validateRecordingName(name);
    requireRecordingStore(*this);
    std::filesystem::create_directories(hostDir);
    const auto destination = hostDir / name;
    if(std::filesystem::exists(destination)) {
        throw std::runtime_error("Record download destination already exists: " + destination.string());
    }
    std::filesystem::create_directories(destination);
    try {
        const auto files = pimpl->rpcCallChecked<std::vector<std::tuple<std::string, std::uint64_t>>>("recordStoreListFiles", name);
        std::uint64_t total = 0;
        for(const auto& file : files) total += std::get<1>(file);
        if(total > 0) Logging::getInstance().logger.warn("Record download {} bytes", total);
        std::uint64_t done = 0;
        int lastBucket = 0;
        constexpr std::uint64_t chunkBytes = 1024ull * 1024ull;
        auto noteProgress = [&]() {
            if(total == 0) return;
            const int bucket = static_cast<int>((done * 100) / total) / 10 * 10;
            if(bucket < lastBucket + 10) return;
            lastBucket = bucket;
            Logging::getInstance().logger.info("Record download {}/{} bytes", done, total);
        };
        for(const auto& file : files) {
            const auto& relative = std::get<0>(file);
            const auto size = std::get<1>(file);
            if(rejectedStorePath(relative)) {
                throw std::runtime_error("Record download rejected path: " + relative);
            }
            const auto outputPath = destination / relative;
            std::filesystem::create_directories(outputPath.parent_path());
            std::ofstream output(outputPath, std::ios::binary);
            if(!output) {
                throw std::runtime_error("Record download could not create " + outputPath.string());
            }
            std::uint64_t offset = 0;
            while(offset < size) {
                const auto length = std::min(chunkBytes, size - offset);
                auto bytes = pimpl->rpcCallChecked<std::vector<std::uint8_t>>("recordStoreReadChunk", name, relative, offset, length);
                if(bytes.empty() || bytes.size() > length) {
                    throw std::runtime_error("Record download returned an invalid chunk");
                }
                // ofstream::write takes char*. The chunk is raw file bytes.
                output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
                if(!output) {
                    throw std::runtime_error("Record download write failed");
                }
                offset += static_cast<std::uint64_t>(bytes.size());
                done += static_cast<std::uint64_t>(bytes.size());
                noteProgress();
            }
            output.close();
            if(!output) throw std::runtime_error("Record download close failed");
        }
        if(total > 0 && lastBucket < 100) {
            Logging::getInstance().logger.info("Record download {}/{} bytes", total, total);
        }
    } catch(...) {
        std::error_code error;
        std::filesystem::remove_all(destination, error);
        throw;
    }
}

void DeviceBase::deleteRecording(const std::string& name) {
    validateRecordingName(name);
    requireRecordingStore(*this);
    pimpl->rpcCallCheckedVoid("recordStoreDelete", name);
}

void DeviceBase::prepareRecordingDownload() {
    prepareRecordingDownloadWithStatus();
}

std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>> DeviceBase::prepareRecordingDownloadWithStatus() {
    requireRecordingStore(*this);
    return pimpl->rpcCallChecked<std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>>>("recordStorePrepareDownload");
}

ReplayCacheInfo DeviceBase::getReplayCacheInfo() {
    requireReplayCache(*this);
    using Row = std::tuple<std::string, std::int32_t, std::string, std::uint64_t, std::int64_t, bool>;
    const auto reply = pimpl->rpcCallChecked<std::tuple<std::uint64_t, std::uint64_t, std::vector<Row>>>("replayCacheInfo");
    ReplayCacheInfo info;
    info.limitBytes = std::get<0>(reply);
    info.usedBytes = std::get<1>(reply);
    for(const auto& row : std::get<2>(reply)) {
        ReplayCacheEntry entry;
        entry.key = std::get<0>(row);
        entry.kind = static_cast<ReplayCacheKind>(std::get<1>(row));
        entry.sourceHash = std::get<2>(row);
        entry.sizeBytes = std::get<3>(row);
        entry.lastUseMs = std::get<4>(row);
        entry.inUse = std::get<5>(row);
        info.entries.push_back(std::move(entry));
    }
    return info;
}

void DeviceBase::setReplayCacheLimit(std::uint64_t bytes) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheSetLimit", bytes);
}

void DeviceBase::clearReplayCache() {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheClear");
}

std::tuple<bool, std::string, std::uint64_t> DeviceBase::replayCacheQuery(const std::string& hash) {
    requireReplayCache(*this);
    return pimpl->rpcCallChecked<std::tuple<bool, std::string, std::uint64_t>>("replayCacheQuery", hash);
}

void DeviceBase::replayCacheBegin(const std::string& hash, std::uint64_t totalBytes) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheBegin", hash, totalBytes);
}

std::tuple<bool, std::string, std::uint64_t> DeviceBase::replayCachePrepareFile(const std::string& hash, std::uint64_t totalBytes) {
    requireReplayCache(*this);
    return pimpl->rpcCallChecked<std::tuple<bool, std::string, std::uint64_t>>("replayCachePrepareFile", hash, totalBytes);
}

std::tuple<bool, std::string, std::uint64_t> DeviceBase::replayCacheBeginDirectory(const std::string& hash, const std::map<std::string, std::uint64_t>& files) {
    requireReplayCache(*this);
    return pimpl->rpcCallChecked<std::tuple<bool, std::string, std::uint64_t>>("replayCacheBeginDirectory", hash, files);
}

void DeviceBase::replayCacheWrite(const std::string& hash, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheWrite", hash, offset, bytes);
}

void DeviceBase::replayCacheWriteFile(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheWriteFile", hash, filename, offset, bytes);
}

void DeviceBase::replayCacheCommit(const std::string& hash) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheCommit", hash);
}

void DeviceBase::replayCacheAbort(const std::string& hash) {
    requireReplayCache(*this);
    pimpl->rpcCallCheckedVoid("replayCacheAbort", hash);
}

void DeviceBase::replayCacheRelease(const std::vector<std::string>& keys) {
    requireReplayCache(*this);
    // NanoRPC's argument-tuple conversion interprets a two-string vector as
    // a JSON object. Release keys individually to preserve the existing wire format.
    for(const auto& key : keys) {
        pimpl->rpcCallCheckedVoid("replayCacheRelease", std::vector<std::string>{key});
    }
}

std::tuple<int, int, double> DeviceBase::replayCacheSourceSize(const std::string& absolutePath) {
    requireReplayCache(*this);
    return pimpl->rpcCallChecked<std::tuple<int, int, double>>("replayCacheSourceSize", absolutePath);
}

}  // namespace dai
