#include "depthai/device/DeviceBase.hpp"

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
#include <set>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

#include "DeviceLogger.hpp"
#include "XLink/XLink.h"
#include "XLink/XLinkTime.h"
#include "depthai-bootloader-shared/Bootloader.hpp"
#include "depthai-bootloader-shared/XLinkConstants.hpp"
#include "depthai/build/version.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/device/CrashDump.hpp"
#include "depthai/device/EepromError.hpp"
#include "depthai/log/LogConstants.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/log/LogMessage.hpp"
#include "depthai/pipeline/Assets.hpp"
#include "depthai/pipeline/node/internal/XLinkIn.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "depthai/utility/Serialization.hpp"
#include "depthai/xlink/XLinkConstants.hpp"
#include "device/CrashDumpManager.hpp"
#include "device/DeviceGate.hpp"
#include "device/DeviceReplayCache.hpp"
#include "device/RpcExchange.hpp"
#include "device/StereoPairUtils.hpp"
#include "nanorpc/core/client.h"
#include "nanorpc/packer/nlohmann_msgpack.h"
#include "pipeline/Pipeline.hpp"
#include "properties/GlobalProperties.hpp"
#include "spdlog/details/os.h"
#include "spdlog/fmt/bin_to_hex.h"
#include "spdlog/fmt/chrono.h"
#include "spdlog/sinks/stdout_color_sinks.h"
#include "spdlog/spdlog.h"
#include "utility/EepromDataParser.hpp"
#include "utility/Environment.hpp"
#include "utility/HolisticRecordReplay.hpp"
#include "utility/ImuFailureTelemetry.hpp"
#include "utility/Initialization.hpp"
#include "utility/LogCollection.hpp"
#include "utility/Logging.hpp"
#include "utility/PimplImpl.hpp"
#include "utility/Platform.hpp"
#include "utility/RecordingStoreInternal.hpp"
#include "utility/Resources.hpp"
#include "utility/StartupNotifications.hpp"
#include "utility/Telemetry.hpp"
#include "utility/spdlog-fmt.hpp"
#include "xlink/XLinkTimeouts.hpp"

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
    name = dai::platform::lowercase(std::move(name));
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

static bool isHeldByAHost(const deviceDesc_t& desc) {
    if(desc.protocol == X_LINK_LOCAL_SHDMEM) return false;                   // Always booted: the firmware runs on the device itself
    return desc.state == X_LINK_BOOTED || desc.state == X_LINK_GATE_BOOTED;  // Another process has it, or its host just died and it has not rebooted
}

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
                if(searchState == X_LINK_BOOTED && device.protocol != X_LINK_LOCAL_SHDMEM) {  // A booted USB/TCP device is in use; SHDMEM runs on the device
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

        if(cb) cb();

        if(timeout < POOL_SLEEP_TIME) {
            std::this_thread::sleep_for(timeout);
            break;
        } else {
            std::this_thread::sleep_for(POOL_SLEEP_TIME);  // default pool rate
        }
    } while(steady_clock::now() - searchStartTime < timeout);

    for(const auto& invalidDevice : invalidDevices) {
        const auto& invalidDeviceInfo = invalidDevice.second;
        if(invalidDeviceInfo.status == X_LINK_INSUFFICIENT_PERMISSIONS) {
            logger::warn("Insufficient permissions to communicate with {} device with name \"{}\". Make sure udev rules are set",
                         XLinkDeviceStateToStr(invalidDeviceInfo.state),
                         invalidDeviceInfo.name);
        } else {
            logger::warn(
                "Skipping {} device with name \"{}\" ({})", XLinkDeviceStateToStr(invalidDeviceInfo.state), invalidDeviceInfo.name, invalidDeviceInfo.deviceId);
        }
    }

    if(!found) std::tie(found, deviceInfo) = XLinkConnection::getFirstDevice(X_LINK_BOOTED);

    return {found, deviceInfo};
}

std::tuple<bool, DeviceInfo> DeviceBase::getAnyAvailableDevice() {
    return getAnyAvailableDevice(getDefaultSearchTime());
}

std::tuple<bool, DeviceInfo> DeviceBase::getFirstAvailableDevice(bool skipInvalidDevice) {
    auto devices = XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, skipInvalidDevice);
    for(auto searchState : {X_LINK_UNBOOTED, X_LINK_BOOTLOADER, X_LINK_FLASH_BOOTED, X_LINK_GATE, X_LINK_GATE_SETUP}) {
        for(const auto& device : devices) {
            if(device.state == searchState) {
                return {true, device};
            }
        }
    }
    return {false, {}};
}

std::vector<DeviceInfo> DeviceBase::getAllAvailableDevices() {
    std::vector<DeviceInfo> availableDevices;
    auto connectedDevices = XLinkConnection::getAllConnectedDevices();
    for(const auto& d : connectedDevices) {
        if(d.state != X_LINK_BOOTED) availableDevices.push_back(d);
    }
    return availableDevices;
}

std::vector<DeviceInfo> DeviceBase::getAllConnectedDevices() {
    return XLinkConnection::getAllConnectedDevices();
}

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

unsigned int getRPCReadTimeout();
unsigned int getRPCWriteTimeout();

class DeviceBase::Impl {
   public:
    Impl() = default;

    std::shared_ptr<spdlog::sinks::stdout_color_sink_mt> stdoutColorSink = std::make_shared<spdlog::sinks::stdout_color_sink_mt>();
    DeviceLogger logger{"host", {Logging::getInstance().callbackSink, stdoutColorSink}};

    std::thread startupNotificationsThread;

    mutable std::mutex activeTelemetryPipelineIdMtx;  // A copy: device threads send telemetry and must not own the pipeline
    std::string activeTelemetryPipelineId;
    nlohmann::json activeTelemetryImuNode = nlohmann::json::object();
    std::set<std::string> sentImuFailures;  // One event per failure type: a failing driver can log in a loop

    void reportImuFailure(const DeviceBase& device, const std::string& nodeIdName, const std::string& message) {
        if(!utility::Telemetry::isTelemetryEnabled()) {
            return;
        }
        auto imuFailure = utility::imuFailureTelemetry(nodeIdName, message);
        if(imuFailure.is_null()) {
            return;
        }
        {
            std::lock_guard<std::mutex> lock(activeTelemetryPipelineIdMtx);
            if(!sentImuFailures.insert(imuFailure.at("error_type").get<std::string>()).second) {
                return;
            }
            imuFailure.update(activeTelemetryImuNode);
        }
        try {
            utility::Telemetry::getInstance().event(device, "depthai_imu_error", std::move(imuFailure));
        } catch(const std::exception& ex) {
            logger.debug("IMU failure telemetry exception caught: {}", ex.what());
        }
    }

    std::mutex deviceIdMtx;
    std::string deviceId;  // Cached: the ID cannot change while connected

    mutable std::mutex osVersionMtx;
    std::optional<std::string> osVersion;

    struct RpcSession {
        std::shared_ptr<XLinkStream> stream;
        RpcExchange exchange;
        std::unique_ptr<nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>> client;
    };

    std::mutex rpcMutex;
    std::shared_ptr<RpcSession> rpcSession;

    std::mutex replayUploadMtx;  // One upload stream: each RPC reads exactly the bytes that one call writes
    std::shared_ptr<XLinkConnection> replayUploadConnection;
    std::unique_ptr<XLinkStream> replayUploadStream;

    std::mutex recordDownloadMtx;
    std::shared_ptr<XLinkConnection> recordDownloadConnection;
    std::unique_ptr<XLinkStream> recordDownloadStream;

    std::string getOSVersionString() const {
        std::lock_guard<std::mutex> lock(osVersionMtx);
        return osVersion.value_or("");
    }

    void setLogLevel(LogLevel level);
    LogLevel getLogLevel();
    void setPattern(const std::string& pattern);

    template <typename Fn>
    auto runRpcExchange(RpcSession& session, Fn&& fn) {
        std::unique_lock<std::mutex> lock(rpcMutex);  // Held for the whole call, so the responses of threads do not mix

        bool writeTimedOut = false;
        const auto write = [&](const RpcExchange::Buffer& data) {
            if(getLogLevel() == LogLevel::TRACE) {
                logger.trace("RPC: {}", nlohmann::json::from_msgpack(data).dump());
            }

            const auto writeTimeout = getRPCWriteTimeout();
            if(writeTimeout > 0) {
                const auto success = session.stream->write(data, std::chrono::milliseconds(writeTimeout));
                if(!success) {
                    writeTimedOut = true;
                    throw std::runtime_error("RPC write timed out in " + std::to_string(writeTimeout) + "ms");
                }
            } else {
                session.stream->write(data);
            }
        };

        const auto readTimeoutMs = getRPCReadTimeout();
        std::optional<std::chrono::steady_clock::time_point> deadline;
        const auto read = [&]() {
            if(readTimeoutMs == 0) {
                dai::logger::trace("Endless wait for RPC client.");
                return session.stream->read();  // endless wait
            }
            const auto now = std::chrono::steady_clock::now();
            if(!deadline) {
                deadline = now + std::chrono::milliseconds(readTimeoutMs);
            }
            if(now >= *deadline) {
                throw XLinkReadError(X_LINK_TIMEOUT, session.stream->getStreamName());
            }
            return session.stream->read(std::chrono::ceil<std::chrono::milliseconds>(*deadline - now));
        };

        try {
            return std::forward<Fn>(fn)(session.exchange, write, read);
        } catch(const std::exception& e) {
            logger.debug("RPC error: {}", e.what());
            if(writeTimedOut) {  // A write timeout does not mean that the link dropped
                throw std::system_error(std::make_error_code(std::errc::timed_out), e.what());
            }
            throw std::system_error(std::make_error_code(std::errc::io_error), "Device already closed or disconnected");
        }
    }

    bool syncRpc() {
        auto session = std::atomic_load(&rpcSession);
        if(!session) throw std::system_error(std::make_error_code(std::errc::not_connected), "Device already closed or disconnected");
        return runRpcExchange(*session, [](RpcExchange& exchange, const auto& write, const auto& read) { return exchange.sync(write, read); });
    }

    template <typename... Args>  // timeout 0 = wait forever
    auto rpcCall(std::chrono::milliseconds timeout, std::string name, Args&&... args) -> decltype(rpcSession->client->call(std::string(name),
                                                                                                                           std::forward<Args>(args)...)) {
        ScopedRpcTimeout guard(timeout);
        return rpcCall(std::move(name), std::forward<Args>(args)...);
    }

    template <typename... Args>
    auto rpcCall(std::string name, Args&&... args) -> decltype(rpcSession->client->call(std::string(name), std::forward<Args>(args)...)) {
        auto session = std::atomic_load(&rpcSession);
        if(!session) throw std::system_error(std::make_error_code(std::errc::not_connected), "Device already closed or disconnected");
        return session->client->call(name, nanorpc::core::hash_id(name), std::forward<Args>(args)...);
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
    auto spdlogLevel = logLevelToSpdlogLevel(level, spdlog::level::warn);
    logger.set_level(spdlogLevel);
}

LogLevel DeviceBase::Impl::getLogLevel() {
    return spdlogLevelToLogLevel(logger.level(), LogLevel::WARN);
}

void DeviceBase::tryGetDevice() {
    bool found = false;
    std::tie(found, deviceInfo) = getAnyAvailableDevice();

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
            telemetryEventRunning = false;  // Stop now, join only after closeImpl() unblocks the XLink reads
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
                continue;  // Expected at shutdown: the closed connection ends the blocked stream read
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
            {"device_model", platform::lowercase(getProductName())},
            {"platform", platform::lowercase(getPlatformAsString())},
            {"protocol", telemetryProtocolName(deviceInfo.protocol)},
            {"protocol_speed", telemetryProtocolSpeed(deviceInfo.protocol, getUsbSpeed())},
            {"standalone", isLoopbackDeviceName(deviceInfo.name) || deviceInfo.protocol == X_LINK_LOCAL_SHDMEM},
        };
        if(auto osVersion = pimpl->getOSVersionString(); !osVersion.empty()) properties["device_os_version"] = std::move(osVersion);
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
    std::chrono::milliseconds protocolTimeout =  // TCP_IP_OR_LOCAL_SHDMEM may use TCP; LOCAL_SHDMEM is a local socket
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

        crashDumpHandled.store(true);  // Set before the callback: its failures must not deliver this dump again

        decltype(crashdumpCallback) callbackCopy;

        {  // A copy: the callback can set a new callback, which would deadlock
            std::unique_lock<std::mutex> l(crashdumpCallbackMtx);
            callbackCopy = crashdumpCallback;
        }

        if(callbackCopy) callbackCopy(crashDump);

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
    do {  // Retry: the gate can return 404 while the dump of a CRASHED session is generated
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
            try {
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
            } catch(const std::exception& ex) {
                if(crashDumpHandled.load()) {
                    pimpl->logger.warn("Crash dump was retrieved, but callback delivery or archive persistence failed: {}", ex.what());
                } else {
                    pimpl->logger.warn("Crash dump retrieval after the reboot failed: {}", ex.what());
                }
                return;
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
    const DeviceInfo info = getDeviceInfo();  // Locked: the monitor thread rewrites deviceInfo until it is joined below
    auto timeout = getCrashdumpTimeout(info.protocol);
    bool crashDumpCollectionEnabled = isCrashDumpCollectionEnabled();
    bool shouldGetCrashDump = false;
    bool isRvc2 = info.platform == X_LINK_MYRIAD_X;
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
    if(!isRvc2 && gate) {
        try {
            auto gateState = gate->getState();
            crashed = (gateState == DeviceGate::SessionState::CRASHED || gateState == DeviceGate::SessionState::DESTROYED);
            waitForGate = !pimpl->rpcCallChecked<bool>("isRunning");
            pimpl->logger.debug("Will wait for gate: {}", waitForGate);
        } catch(const std::exception& ex) {
            pimpl->logger.debug("isRunning call error: {}", ex.what());
        }
    }

    connection->close();  // Close first: XLink calls then unblock semaphore waits, which unblocks the queues

    if(gate && !waitForGate) {
        gate->destroySession();
    }
    {
        std::lock_guard<std::mutex> lock(watchdogMtx);
        watchdogRunning = false;
        watchdogCondVar.notify_all();
    }

    if(monitorThread.joinable() && monitorThread.get_id() != std::this_thread::get_id()) monitorThread.join();  // First: it re-creates the threads below

    if(watchdogThread.joinable()) watchdogThread.join();

    timesyncRunning = false;
    loggingRunning = false;
    profilingRunning = false;

    if(timesyncThread.joinable()) timesyncThread.join();
    if(loggingThread.joinable()) loggingThread.join();
    if(profilingThread.joinable()) profilingThread.join();
    if(pimpl->startupNotificationsThread.joinable()) pimpl->startupNotificationsThread.join();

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

    {
        std::lock_guard<std::mutex> lock(pimpl->replayUploadMtx);
        pimpl->replayUploadStream.reset();
        pimpl->replayUploadConnection.reset();
    }
    {
        std::lock_guard<std::mutex> lock(pimpl->recordDownloadMtx);
        pimpl->recordDownloadStream.reset();
        pimpl->recordDownloadConnection.reset();
    }
    std::atomic_store(&pimpl->rpcSession, decltype(pimpl->rpcSession){});
    {
        std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
        telemetryEventStream = nullptr;
    }

    if(!dumpOnly) {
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

bool DeviceBase::isClosed() const {  // The result can be stale as soon as it returns
    std::unique_lock<std::mutex> lock(closedMtx);
    return closed || !watchdogRunning;
}

bool DeviceBase::hasCrashed() const {
    return crashed;  // buffered value
}

DeviceBase::~DeviceBase() {
    DeviceBase::close();
    if(monitorThread.joinable() && monitorThread.get_id() != std::this_thread::get_id()) monitorThread.join();
}

void DeviceBase::init(UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg;
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, false);
}
void DeviceBase::init(const Pipeline& pipeline, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg = pipeline.getDeviceConfig();
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, true);
}
void DeviceBase::init(const Config& config, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd) {
    Config cfg = config;
    cfg.board.usb.maxSpeed = maxUsbSpeed;
    init2(cfg, pathToMvcmd, {});
}

void DeviceBase::init2(Config cfg, const std::filesystem::path& pathToMvcmd, bool hasPipeline, bool reconnect) {
    if(!dumpOnly) initialize();

    PrevInfo prev;
    prev.deviceInfo = deviceInfo;
    prev.cfg = cfg;
    prev.pathToMvcmd = std::filesystem::path(pathToMvcmd);
    prev.hasPipeline = hasPipeline;

    config = cfg;
    firmwarePath = pathToMvcmd;
    crashDumpHandled.store(false);

    config.board.nonExclusiveMode = config.nonExclusiveMode;

    {
        auto deviceLogLevel = config.logLevel.value_or(spdlogLevelToLogLevel(logger::get_level()));
        setLogOutputLevel(config.outputLogLevel.value_or(deviceLogLevel));
    }

    XLinkDeviceState_t expectedBootState = X_LINK_BOOTED;
    if(config.nonExclusiveMode) {
        expectedBootState = X_LINK_BOOTED_NON_EXCLUSIVE;
    }

    if(deviceInfo.state == X_LINK_ANY_STATE || deviceInfo.protocol == X_LINK_ANY_PROTOCOL) {
        auto timeout = getDefaultSearchTime();
        auto startSearchTime = std::chrono::steady_clock::now();
        auto deadline = startSearchTime + timeout;
        constexpr auto SEARCH_INTERVAL = std::chrono::milliseconds(100);
        const bool waitForHeldDevice = deviceInfo.state == X_LINK_ANY_STATE && timeout > std::chrono::milliseconds(0);  // 0: connect at once
        const auto bootupTimeout = xlink::getBootupTimeout();

        deviceDesc_t foundDesc = {};
        XLinkError_t ret = X_LINK_DEVICE_NOT_FOUND;
        bool sawHeldDevice = false;
        bool sawReboot = false;
        do {
            if(reconnect && isClosing) throw std::runtime_error("Device closed during the reconnection");  // close() joins the monitor thread that runs this
            ret = XLinkConnection::findFirstSuitableDevice(deviceInfo, foundDesc);
            if(ret == X_LINK_SUCCESS) {
                if(!(waitForHeldDevice && isHeldByAHost(foundDesc))) {
                    pimpl->logger.trace("Found device by given DeviceInfo: {}", deviceInfo.toString());
                    break;
                }
                if(!sawHeldDevice) {
                    sawHeldDevice = true;
                    pimpl->logger.info("Device {} is held by a host, waiting up to {} for it to become available", DeviceInfo(foundDesc).toString(), timeout);
                }
            } else if(sawHeldDevice && !sawReboot) {
                sawReboot = true;  // A held device that stops answering is rebooting: it gets the boot time on top of the search time
                deadline += bootupTimeout;
                pimpl->logger.info("Device {} stopped answering, it is rebooting: waiting up to {} more for it", deviceInfo.toString(), bootupTimeout);
            }
            const auto remaining = deadline - std::chrono::steady_clock::now();
            if(remaining <= std::chrono::steady_clock::duration::zero()) break;
            std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(SEARCH_INTERVAL, remaining));
        } while(std::chrono::steady_clock::now() < deadline);
        if(reconnect && isClosing) throw std::runtime_error("Device closed during the reconnection");  // Set during the last search or sleep

        if(ret == X_LINK_SUCCESS) {
            if(sawHeldDevice && isHeldByAHost(foundDesc)) {
                pimpl->logger.warn("Device {} is still held by a host after the search time of {}", DeviceInfo(foundDesc).toString(), timeout);
            }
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
            if(sawReboot) {
                pimpl->logger.warn(
                    "Device {} was held by a host, then stopped answering and did not come back within the search time of {} plus the boot timeout of "
                    "{}: retry, or raise DEPTHAI_BOOTUP_TIMEOUT",
                    deviceInfo.toString(),
                    timeout,
                    bootupTimeout);
            }
            pimpl->logger.error("Searched, but no actual device found by given DeviceInfo: {}", deviceInfo.toString());
        }
    }

    if(hasPipeline) {
        pimpl->logger.debug("Device - pipeline serialized, OpenVINO version: {}", OpenVINO::getVersionName(config.version));
    } else {
        pimpl->logger.debug("Device - OpenVINO version: {}", OpenVINO::getVersionName(config.version));
    }

    pimpl->setPattern(fmt::format("[{}] [{}] {}", deviceInfo.deviceId, deviceInfo.name, LOG_DEFAULT_PATTERN));

    std::chrono::milliseconds watchdogTimeout = device::XLINK_USB_WATCHDOG_TIMEOUT;
    if(deviceInfo.protocol == X_LINK_TCP_IP || deviceInfo.protocol == X_LINK_TCP_IP_OR_LOCAL_SHDMEM) {
        watchdogTimeout = device::XLINK_TCP_WATCHDOG_TIMEOUT;  // LOCAL_SHDMEM keeps the USB timeout: local socket, no network jitter
    }
    auto watchdogMsStr = utility::getEnvAs<std::string>("DEPTHAI_WATCHDOG", "");
    if(watchdogMsStr.empty() && isDebuggerEnabled()) {
        watchdogMsStr = "0";
    }
    if(!watchdogMsStr.empty()) {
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
        try {
            int deviceDebug{std::stoi(deviceDebugStr)};
            config.board.logDevicePrints = deviceDebug;
        } catch(const std::invalid_argument& e) {
            pimpl->logger.warn("DEPTHAI_DEBUG value invalid: {}, should be a number (non-zero to enable)", e.what());
        }
    }

    if(getLogOutputLevel() <= LogLevel::DEBUG) {
        nlohmann::json jBoardConfig = config.board;
        pimpl->logger.debug("Device - BoardConfig: {} \nlibnop:{}", jBoardConfig.dump(), spdlog::to_hex(utility::serialize(config.board)));
    }

    if(deviceInfo.state == X_LINK_UNBOOTED) {
        std::vector<std::uint8_t> fwWithConfig = Resources::getInstance().getDeviceFirmware(config, pathToMvcmd);
        connection = std::make_shared<XLinkConnection>(deviceInfo, std::move(fwWithConfig));
    } else if(deviceInfo.state == X_LINK_BOOTLOADER || deviceInfo.state == X_LINK_FLASH_BOOTED) {
        std::vector<std::uint8_t> fwWithConfig = Resources::getInstance().getDeviceFirmware(config, pathToMvcmd);
        {  // Scope disconnects DeviceBootloader
            DeviceBootloader bl(deviceInfo);
            auto version = bl.getVersion();
            bootloaderVersion = version;

            if(version >= DeviceBootloader::Version(0, 0, 12)) {  // Bootloader >= 0.0.12 can boot directly; older ones go through the USB ROM bootloader
                using namespace std::chrono;
                auto t1 = steady_clock::now();
                bl.bootMemory(fwWithConfig);
                auto t2 = steady_clock::now();
                pimpl->logger.debug("Booting FW with Bootloader. Version {}, Time taken: {}", version.toString(), duration_cast<milliseconds>(t2 - t1));

                deviceInfo.state = expectedBootState;
            } else {
                bl.bootUsbRomBootloader();
                pimpl->logger.debug("Booting FW by jumping to USB ROM Bootloader first. Bootloader Version {}", version.toString());

                {
                    std::lock_guard<std::mutex> lock(deviceInfoMtx);
                    deviceInfo.state = X_LINK_UNBOOTED;
                }
            }
        }

        connection = std::make_shared<XLinkConnection>(deviceInfo, std::move(fwWithConfig), expectedBootState);

    } else if(deviceInfo.state == X_LINK_BOOTED) {
        connection = std::make_shared<XLinkConnection>(deviceInfo, X_LINK_BOOTED);
    } else if(deviceInfo.state == X_LINK_GATE || deviceInfo.state == X_LINK_GATE_BOOTED || deviceInfo.state == X_LINK_GATE_SETUP) {
        gate = std::make_unique<DeviceGate>(deviceInfo);

        if(logger::get_level() <= spdlog::level::debug) {
            auto info = gate->getAllVersion();
            logger::debug("OS version: {}, Gate version: {}", info.os, info.gate);
        }

        // Create and start session
        // TODO Tie create and start session together. Split for now, since in some cases starting the session works, even if creating failed.
        std::string createError;
        if(!gate->createSession()) {
            createError = gate->getLastError();
            logger::error("Could not create the session on gate!");
        }

        if(!gate->startSession()) {
            std::string reason = gate->getLastError();
            if(!createError.empty()) reason = createError + "; " + reason;
            throw std::runtime_error(
                fmt::format("Device '{}' is reachable, but its gate could not start the DepthAI firmware session ({}). ", deviceInfo.name, reason));
        }
        connection = std::make_shared<XLinkConnection>(deviceInfo, X_LINK_ANY_STATE);
    } else {
        throw std::runtime_error("Cannot find any device with given deviceInfo");
    }

    {
        const DeviceInfo connectedDeviceInfo = connection->getDeviceInfo();
        std::lock_guard<std::mutex> lock(deviceInfoMtx);
        deviceInfo.state = expectedBootState;
        deviceInfo.protocol = connectedDeviceInfo.protocol;
        deviceInfo.deviceId = connectedDeviceInfo.deviceId;  // Without a search above, only the connection knows the id and the platform
        deviceInfo.platform = connectedDeviceInfo.protocol == X_LINK_LOCAL_SHDMEM ? X_LINK_RVC4 : connectedDeviceInfo.platform;
    }

    auto rpcSession = std::make_shared<DeviceBase::Impl::RpcSession>();
    rpcSession->stream = std::make_shared<XLinkStream>(connection, device::XLINK_CHANNEL_MAIN_RPC, device::XLINK_USB_BUFFER_MAX_SIZE);
    {
        std::lock_guard<std::mutex> lock(telemetryEventStreamMtx);
        telemetryEventStream = std::make_shared<XLinkStream>(connection, device::XLINK_CHANNEL_TELEMETRY, device::XLINK_USB_BUFFER_MAX_SIZE);
    }

    rpcSession->client =
        std::make_unique<nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>>([this, session = rpcSession.get()](const RpcExchange::Buffer& request) {
            return pimpl->runRpcExchange(*session,
                                         [&](RpcExchange& exchange, const auto& write, const auto& read) { return exchange.call(request, write, read); });
        });
    std::atomic_store(&pimpl->rpcSession, std::move(rpcSession));

    if(watchdogTimeout > std::chrono::milliseconds(0)) {  // Own stream, so long RPC calls do not delay the watchdog pings
        {
            std::unique_lock<std::mutex> lock(lastWatchdogPingTimeMtx);
            lastWatchdogPingTime = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        }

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
                    auto sleepDuration = (deviceInfo.protocol == X_LINK_TCP_IP || deviceInfo.protocol == X_LINK_TCP_IP_OR_LOCAL_SHDMEM) ? watchdogTimeout / 4
                                                                                                                                        : watchdogTimeout / 2;
                    watchdogCondVar.wait_for(lock, sleepDuration, [this]() { return !watchdogRunning; });
                }
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Watchdog thread exception caught: {}", ex.what());
            }

            watchdogRunning = false;
        });

        if(!reconnect) monitorThread = std::thread(&DeviceBase::monitorCallback, this, watchdogTimeout, prev);
    } else {
        watchdogRunning = true;  // It also means that the device is not closed
    }

    if(!dumpOnly) {
        try {
            auto level = spdlogLevelToLogLevel(logger::get_level());
            setLogLevel(config.logLevel.value_or(level));

            if(config.dangerousIrPowerOverride) {
                if(getPlatform() != Platform::RVC2) throw std::invalid_argument("dangerousIrPowerOverride is only supported on RVC2");
                pimpl->rpcCallCheckedVoid("enableDangerousIrPowerOverride");
                pimpl->logger.warn("DANGEROUS: IR dot/flood shared power budget disabled. Full power can cause power instability and device crashes.");
            }

            setSystemInformationLoggingRate(DEFAULT_SYSTEM_INFORMATION_LOGGING_RATE_HZ);
            hasMockedFeatures = false;  // Handle reconnection case
            mockCameraFeatures(utility::getEnvAs<std::string>("DEPTHAI_REPLAY", ""));
        } catch(const std::exception&) {
            if(!reconnect) close();  // On reconnect the monitor thread rolls back; close() would join it from itself
            throw;
        }

        timesyncThread = std::thread([this]() {
            using namespace std::chrono;

            try {
                XLinkStream stream(connection, device::XLINK_CHANNEL_TIMESYNC, 128);
                while(timesyncRunning) {
                    XLinkTimespec timestamp;
                    stream.read(timestamp);

                    stream.write(&timestamp, sizeof(timestamp));
                }
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Timesync thread exception caught: {}", ex.what());
            }

            timesyncRunning = false;
        });

        loggingThread = std::thread([this]() {
            using namespace std::chrono;
            std::vector<LogMessage> messages;
            try {
                XLinkStream stream(connection, device::XLINK_CHANNEL_LOG, 128);
                while(loggingRunning) {
                    auto log = stream.read();

                    try {
                        utility::deserialize(log, messages);

                        pimpl->logger.trace("Log vector decoded, size: {}", messages.size());

                        for(const auto& msg : messages) {
                            pimpl->logger.logMessage(msg);
                            pimpl->reportImuFailure(*this, msg.nodeIdName, msg.payload);
                        }

                        {
                            std::unique_lock<std::mutex> l(logCallbackMapMtx);
                            for(const auto& msg : messages) {
                                for(const auto& kv : logCallbackMap) {
                                    const auto& cb = kv.second;
                                    if(cb) cb(msg);
                                }
                            }
                        }

                    } catch(const nlohmann::json::exception& ex) {
                        pimpl->logger.error("Exception while parsing or calling callbacks for log message from device: {}", ex.what());
                    }
                }
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Log thread exception caught: {}", ex.what());
            }

            loggingRunning = false;
        });

        if(utility::getEnvAs<std::string>("DEPTHAI_PROFILING", "") == "1") {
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

        try {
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
            {
                std::lock_guard<std::mutex> lock(pimpl->osVersionMtx);
                pimpl->osVersion.reset();  // Reconnect: drop the previous connection's value
            }
            try {
                getOSVersion();
            } catch(const std::exception& ex) {
                pimpl->logger.debug("Could not read device OS version: {}", ex.what());
            }
            startTelemetryLifecycle(reconnect);
        } catch(const std::exception&) {
            if(!reconnect) close();  // On reconnect the monitor thread rolls back; close() would join it from itself
            throw;
        }

#ifdef DEPTHAI_ENABLE_CURL
        if(!reconnect) {
            try {
                const auto disableNotificationsEnv = utility::getEnvAs<std::string>("DEPTHAI_DISABLE_STARTUP_NOTIFICATIONS", "");
                if(disableNotificationsEnv != "1" && disableNotificationsEnv != "true") {
                    pimpl->startupNotificationsThread =
                        std::thread([this, platform = getPlatform(), protocol = getProtocol(), osVersion = pimpl->getOSVersionString()]() {
                            try {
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
                std::unique_lock<std::mutex> lock(watchdogMtx);
                watchdogCondVar.wait_for(lock, watchdogTimeout, [this]() { return !watchdogRunning; });
                decltype(lastWatchdogPingTime) prevPingTime;
                {
                    std::unique_lock<std::mutex> lock(lastWatchdogPingTimeMtx);
                    prevPingTime = lastWatchdogPingTime;
                }
                if(watchdogRunning && std::chrono::steady_clock::now() - prevPingTime > watchdogTimeout * 2) {
                    pimpl->logger.warn(
                        "Monitor thread (device: {} [{}]) - ping was missed, closing the device connection", deviceInfo.deviceId, deviceInfo.name);
                    watchdogRunning = false;
                } else if(!watchdogRunning && !isClosing)
                    pimpl->logger.warn("Monitor thread (device: {} [{}]) - Watchdog stopped, closing device connection", deviceInfo.deviceId, deviceInfo.name);
            }
            connection->close();
            if(!isClosing) {
                notifyPipelineDeviceState(DeviceState::DISCONNECTED);
            }
            if(isClosing) {
                notifyPipelineDeviceState(DeviceState::FAILED);  // Closed on purpose: gone for good; the pipeline decides whether to stop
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
                waitForRebootAndCollectCrashDump();
                break;
            }

            std::chrono::milliseconds reconnectTimeout(reconnectionTimeoutMs);

            pimpl->logger.warn("Closed connection\n");
            const XLinkProtocol_t lostProtocol = getDeviceInfo().protocol;
            const std::string lostDeviceId = getDeviceInfo().getDeviceId();  // prev.deviceInfo may have no id (init2 fills it): read the live one first
            const XLinkPlatform_t lostPlatform = getDeviceInfo().platform;   // Same for the platform: DeviceInfo("<ip>") has X_LINK_ANY_PLATFORM
            auto restoreDeviceInfo = [this, &prev, &lostDeviceId, lostPlatform]() {
                std::lock_guard<std::mutex> lock(deviceInfoMtx);
                deviceInfo = prev.deviceInfo;  // init2 mutates deviceInfo; pin the id so the search cannot pick another device
                if(deviceInfo.deviceId.empty()) deviceInfo.deviceId = lostDeviceId;
                if(deviceInfo.platform == X_LINK_ANY_PLATFORM) deviceInfo.platform = lostPlatform;  // closeImpl() tells RVC2 from gate devices by it
            };
            restoreDeviceInfo();
            watchdogRunning = true;
            timesyncRunning = true;
            loggingRunning = true;
            profilingRunning = true;
            int attempts = 0;
            pimpl->logger.warn("Attempting to reconnect. Timeout is {}\n", reconnectTimeout);
            auto reconnected = false;
            auto waitForLostDevice = [this, &lostDeviceId](std::chrono::milliseconds timeout) -> bool {  // Not any device: healthy ones would match at once
                auto waitStart = std::chrono::steady_clock::now();
                do {
                    if(isClosing) return false;  // close() joins this thread
                    if(lostDeviceId.empty()) {
                        if(std::get<0>(getAnyAvailableDevice(std::chrono::milliseconds(500)))) return true;  // Short slices, so close() is honoured promptly
                    } else {
                        if(std::get<0>(XLinkConnection::getDeviceById(lostDeviceId, X_LINK_ANY_STATE, false))) return true;
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    }
                } while(std::chrono::steady_clock::now() - waitStart < timeout);
                return false;
            };
            auto rollbackAttempt = [this](const DeviceGate* gateBefore) {  // init2 can throw with threads running; assigning over a joinable thread terminates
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
                    try {  // End the session, else the device stays busy for the next attempt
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
                if(isClosing) break;  // close() joins this thread: no further attempts, no RECONNECTING notifications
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
                            const bool hasPendingCrashDump = hasCrashDump();  // Before the callback: it can crash or disconnect the device again at once
                            crashed = hasPendingCrashDump;
                            if(!hasPendingCrashDump) {
                                crashDumpHandled.store(false);
                            }
                        }
                        if(shared) shared->resetConnections(this);
                        reconnected = true;
                        break;
                    } catch(const std::exception& ex) {
                        pimpl->logger.warn("Reconnection attempt failed: {}", ex.what());  // A seen device can be not connectable yet
                        rollbackAttempt(gateBefore);
                    }
                }
                pimpl->logger.warn("Reconnection unsuccessful, trying again. Attempts left: {}\n", maxReconnectionAttempts - attempts - 1);
            }
            if(!reconnected) {
                if(reconnectionCallback) reconnectionCallback(ReconnectionStatus::RECONNECT_FAILED);
                pimpl->logger.warn("Reconnection unsuccessful, closing the device\n");
                if(!gate && !isClosing && !crashDumpHandled.load()) {
                    {
                        std::lock_guard<std::mutex> lock(deviceInfoMtx);
                        deviceInfo.protocol = lostProtocol;
                    }
                    waitForRebootAndCollectCrashDump();
                }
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
    return getDeviceId();
}

std::string DeviceBase::getDeviceId() {
    std::lock_guard<std::mutex> lock(pimpl->deviceIdMtx);
    if(pimpl->deviceId.empty()) {
        pimpl->deviceId = pimpl->rpcCallChecked<std::string>("getMxId");
    }
    return pimpl->deviceId;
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

void DeviceBase::setActiveTelemetryPipeline(std::string telemetryPipelineId, nlohmann::json imuNode) {
    std::lock_guard<std::mutex> lock(pimpl->activeTelemetryPipelineIdMtx);
    pimpl->activeTelemetryPipelineId = std::move(telemetryPipelineId);
    pimpl->activeTelemetryImuNode = std::move(imuNode);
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
    auto outcome = detail::StereoPairSearch::DONE;
    auto stereoPairs = detail::findStereoPairs(
        [this]() { return getCalibration(); }, [this]() { return readFactoryCalibration(); }, [this]() { return getConnectedCameraFeatures(); }, &outcome);
    if(outcome == detail::StereoPairSearch::NO_CALIBRATION) {
        pimpl->logger.info("No calibration found.");
    } else if(outcome == detail::StereoPairSearch::FAILED) {  // no intrinsics / extrinsics stored
        pimpl->logger.warn("No stereo pairs found: check calibration.");
    }
    return stereoPairs;
}

std::unordered_map<CameraBoardSocket, std::string> DeviceBase::getCameraSensorNames() {
    return pimpl->rpcCallChecked<std::unordered_map<CameraBoardSocket, std::string>>("getCameraSensorNames");
}

std::string DeviceBase::getConnectedIMU() {
    isClosed();
    auto imu = pimpl->rpcCallChecked<std::string>("getConnectedIMU");
    return imu == "NONE" ? std::string{} : imu;  // RVC4 firmware reports a missing IMU as "NONE"
}

void DeviceBase::crashDevice() {
    isClosed();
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
    std::lock_guard<std::mutex> lock(pimpl->osVersionMtx);
    if(!pimpl->osVersion) {
        pimpl->osVersion = getPlatform() == Platform::RVC4 ? pimpl->rpcCallChecked<std::string>("getOSVersion") : std::string{};
    }
    return *pimpl->osVersion;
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

uint64_t DeviceBase::getFlashMemorySize() {
    return pimpl->rpcCallChecked<uint64_t>("getFlashMemorySize");
}

constexpr size_t FLASH_SECTOR_SIZE = 64 * 1024;

std::vector<uint8_t> DeviceBase::flashRead(uint32_t size, uint32_t offset) {
    std::vector<uint8_t> data;
    while(data.size() < size) {
        const auto count = static_cast<uint32_t>(std::min(FLASH_SECTOR_SIZE, size - data.size()));
        const auto chunk = pimpl->rpcCallChecked<std::vector<uint8_t>>("flashRead", count, static_cast<uint32_t>(offset + data.size()));
        data.insert(data.end(), chunk.begin(), chunk.end());
    }
    return data;
}

void DeviceBase::flashWrite(const std::vector<uint8_t>& data, uint32_t offset) {
    if(uint64_t{offset} + data.size() > getFlashMemorySize()) throw std::runtime_error("Write is past the end of the NOR flash");
    for(size_t written = 0; written < data.size();) {
        const size_t count = std::min(FLASH_SECTOR_SIZE - (offset + written) % FLASH_SECTOR_SIZE, data.size() - written);
        const auto begin = data.begin() + static_cast<std::ptrdiff_t>(written);
        pimpl->rpcCallCheckedVoid(
            "flashWrite", std::vector<uint8_t>(begin, begin + static_cast<std::ptrdiff_t>(count)), static_cast<uint32_t>(offset + written));
        written += count;
    }
}

void DeviceBase::flashBootHeader() {
    pimpl->rpcCallCheckedVoid("flashBootHeader");
}

void DeviceBase::flashUsbRecoveryBootHeader() {
    pimpl->rpcCallCheckedVoid("flashUsbRecoveryBootHeader");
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
    try {  // Separate call: getState can hang, so the dump stays for the next run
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
    std::unique_lock<std::mutex> l(logCallbackMapMtx);

    int id = uniqueCallbackId++;

    logCallbackMap[id] = callback;

    return id;
}

bool DeviceBase::removeLogCallback(int callbackId) {
    std::unique_lock<std::mutex> l(logCallbackMapMtx);

    if(logCallbackMap.count(callbackId) == 0) return false;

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

namespace {
void requireNoDistortionRefinements(const EepromData& eepromData) {
    if(!eepromData.distortionRefinements.empty()) {
        throw EepromError(
            "Only an RVC4 device can store distortion refinements, not RVC2 or a camera module. Remove them with "
            "CalibrationHandler::clearDistortionRefinement before flashing, and pass them to the pipeline with Pipeline::setCalibrationData");
    }
}
}  // namespace

void DeviceBase::flashCalibration(const CalibrationHandler& calibrationDataHandler) {
    if(getPlatform() != Platform::RVC4) requireNoDistortionRefinements(calibrationDataHandler.getEepromData());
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
    requireNoDistortionRefinements(calibrationDataHandler.getEepromData());
    camSocket = validatePhysicalCBASocket(camSocket);
    if(!validateCBACalibrationData(calibrationDataHandler)) {
        throw std::runtime_error("CBA calibration data must contain exactly one CameraBoardSocket::CBA cameraData entry.");
    }

    bool factoryPermissions = false;
    bool protectedPermissions = false;
    getFlashingPermissions(factoryPermissions, protectedPermissions);
    pimpl->logger.debug("Flashing calibration. Factory permissions {}, Protected permissions {}", factoryPermissions, protectedPermissions);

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
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readCBACalibration(CameraBoardSocket camSocket) {
    try {
        return readCBACalibration2(camSocket);
    } catch(const EepromError&) {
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
    if(getPlatform() != Platform::RVC4) requireNoDistortionRefinements(calibrationDataHandler.getEepromData());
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
    requireNoDistortionRefinements(calibrationDataHandler.getEepromData());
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
    }
    return CalibrationHandler(eepromData);
}

CBACalibrationHandler DeviceBase::readFactoryCBACalibrationOrDefault(CameraBoardSocket camSocket) {
    try {
        return readFactoryCBACalibration(camSocket);
    } catch(const EepromError&) {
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
    if(isPipelineRunning()) {
        throw std::runtime_error("Pipeline is already running");
    }

    return startPipelineImpl(pipeline);
}

bool DeviceBase::startPipelineImpl(const Pipeline& pipeline) {
    PipelineSchema schema;
    Assets assets;
    std::vector<std::uint8_t> assetStorage;
    pipeline.impl()->serialize(schema, assets, assetStorage, DEFAULT_SERIALIZATION_TYPE, deviceInfo.getDeviceId());  // Must match getPipelineSchema's deviceId

    if(getLogOutputLevel() <= LogLevel::DEBUG) {
        nlohmann::json jSchema = schema;
        pimpl->logger.debug("Schema dump: {}", jSchema.dump());
        nlohmann::json jAssets = assets;
        pimpl->logger.debug("Asset map dump: {}", jAssets.dump());
    }

    logger::trace("Setting pipeline schema.");
    try {
        pimpl->rpcCallCheckedVoid("setPipelineSchema", schema);
    } catch(const std::exception& e) {
        logger::error("Exception during setting pipeline schema: {}", e.what());
        throw;
        return false;
    }

    if(!assetStorage.empty()) {
        logger::trace("Setting assets.");
        try {
            pimpl->rpcCallCheckedVoid("setAssets", assets);
        } catch(const std::exception& e) {
            logger::error("Exception during setting assets: {}", e.what());
            throw;
            return false;
        }

        pimpl->syncRpc();
        const std::string streamAssetStorage = device::XLINK_CHANNEL_ASSET_STORAGE;
        std::exception_ptr writeError;  // An exception leaving a std::thread terminates: the writer stores it, we rethrow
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
            auto deviceId = getDeviceInfo().getDeviceId();  // The RPC transport reports a dropped link as io_error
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

    this->pipelineSchema = schema;  // Save the schema so it can be saved alongside the crashdump

    bool success = false;
    std::string errorMsg;

    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>(std::chrono::seconds(60), "waitForDeviceReady");  // Slow frame sync lock

    if(!success) {
        throw std::runtime_error("Device " + getDeviceId() + " not ready: " + errorMsg);
    }

    std::tie(success, errorMsg) = pimpl->rpcCallChecked<std::tuple<bool, std::string>>("buildPipeline");
    if(success) {
        const bool replayOnDevice = std::any_of(schema.nodes.begin(), schema.nodes.end(), [](const auto& node) {
            return node.second.deviceNode && (node.second.name == "ReplayVideo" || node.second.name == "ReplayMetadataOnly");
        });
        if(replayOnDevice) {
            pimpl->rpcCallCheckedVoid(std::chrono::milliseconds(0), "startPipeline");  // Unpacks and pre-decodes replay sources: no time limit
        } else {
            pimpl->rpcCallCheckedVoid("startPipeline");
        }
    } else {
        const auto buildErrorNodeIdName = errorMsg.substr(0, errorMsg.find(' '));
        pimpl->reportImuFailure(*this, buildErrorNodeIdName, errorMsg);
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

void requireRvc4(const DeviceBase& device, const char* feature) {
    if(device.getDeviceInfo().platform != X_LINK_RVC4) throw std::runtime_error(std::string(feature) + " is not supported");
}

constexpr const char* REPLAY_UPLOAD_STREAM = "__stream_replay_upload";
constexpr const char* RECORD_DOWNLOAD_STREAM = "__stream_record_download";

void writeUploadStream(XLinkStream& stream, const std::vector<std::uint8_t>& bytes) {
    std::size_t offset = 0;
    while(offset < bytes.size()) {
        const auto count = std::min<std::size_t>(device::XLINK_USB_BUFFER_MAX_SIZE, bytes.size() - offset);
        stream.write(bytes.data() + offset, count);
        offset += count;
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
    requireRvc4(*this, "Recording store");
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
    requireRvc4(*this, "Recording store");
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
        std::uint64_t done = 0;
        int lastBucket = 0;
        constexpr std::uint64_t chunkBytes = 1024ull * 1024ull;
        auto readChunk = [&](const std::string& relative, std::uint64_t offset, std::uint64_t length) {
            std::lock_guard<std::mutex> lock(pimpl->recordDownloadMtx);
            if(pimpl->recordDownloadConnection != connection) {
                pimpl->recordDownloadStream.reset();
                pimpl->recordDownloadConnection = connection;
            }
            if(!pimpl->recordDownloadStream) pimpl->recordDownloadStream = std::make_unique<XLinkStream>(connection, RECORD_DOWNLOAD_STREAM, 1);
            auto drainDownloadStream = [&]() {
                std::vector<std::uint8_t> stale;
                while(pimpl->recordDownloadStream->read(stale, std::chrono::milliseconds(0))) {
                }
            };
            drainDownloadStream();
            if(pimpl->syncRpc()) {
                drainDownloadStream();
            }
            std::vector<std::uint8_t> bytes;
            const auto count =
                pimpl->rpcCallChecked<std::uint64_t>("recordStoreReadChunkStream", name, relative, offset, length, std::string(RECORD_DOWNLOAD_STREAM));
            if(count == 0 || count > length) throw std::runtime_error("Record download returned an invalid chunk");
            bytes.reserve(static_cast<std::size_t>(count));
            while(bytes.size() < count) {
                const auto packet = pimpl->recordDownloadStream->read();
                if(packet.empty() || packet.size() > count - bytes.size()) throw std::runtime_error("Record download returned an invalid chunk");
                bytes.insert(bytes.end(), packet.begin(), packet.end());
            }
            return bytes;
        };
        auto noteProgress = [&]() {
            if(total == 0) return;
            const int bucket = static_cast<int>((done * 100) / total) / 10 * 10;
            if(bucket < lastBucket + 10) return;
            lastBucket = bucket;
            Logging::getInstance().logger.warn("Record download {}/{} bytes", done, total);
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
                const auto bytes = readChunk(relative, offset, length);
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
            Logging::getInstance().logger.warn("Record download {}/{} bytes", total, total);
        }
    } catch(...) {
        std::error_code error;
        std::filesystem::remove_all(destination, error);
        throw;
    }
}

void DeviceBase::deleteRecording(const std::string& name) {
    validateRecordingName(name);
    requireRvc4(*this, "Recording store");
    pimpl->rpcCallCheckedVoid("recordStoreDelete", name);
}

std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>> DeviceBase::prepareRecordingDownloadWithStatus() {
    requireRvc4(*this, "Recording store");
    return pimpl->rpcCallChecked<std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>>>("recordStorePrepareDownload");
}

ReplayCacheInfo DeviceBase::getReplayCacheInfo() {
    requireRvc4(*this, "Replay cache");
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
    requireRvc4(*this, "Replay cache");
    pimpl->rpcCallCheckedVoid("replayCacheSetLimit", bytes);
}

void DeviceBase::clearReplayCache() {
    requireRvc4(*this, "Replay cache");
    pimpl->rpcCallCheckedVoid("replayCacheClear");
}

std::tuple<bool, std::string, std::uint64_t> DeviceReplayCache::prepareFile(DeviceBase& device, const std::string& hash, std::uint64_t totalBytes) {
    return device.pimpl->rpcCallChecked<std::tuple<bool, std::string, std::uint64_t>>("replayCachePrepareFile", hash, totalBytes);
}

std::tuple<bool, std::string, std::uint64_t> DeviceReplayCache::beginDirectory(DeviceBase& device,
                                                                               const std::string& hash,
                                                                               const std::map<std::string, std::uint64_t>& files) {
    return device.pimpl->rpcCallChecked<std::tuple<bool, std::string, std::uint64_t>>("replayCacheBeginDirectory", hash, files);
}

void DeviceReplayCache::write(
    DeviceBase& device, const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    auto& pimpl = device.pimpl;
    std::lock_guard<std::mutex> lock(pimpl->replayUploadMtx);
    if(bytes.empty()) return;
    pimpl->syncRpc();
    if(pimpl->replayUploadConnection != device.connection) {
        pimpl->replayUploadStream.reset();
        pimpl->replayUploadConnection = device.connection;
    }
    std::exception_ptr writeError;  // An exception leaving a std::thread terminates: the writer stores it, we rethrow
    std::thread writer([&pimpl, connection = device.connection, &bytes, &writeError]() {
        try {
            if(!pimpl->replayUploadStream) {
                pimpl->replayUploadStream = std::make_unique<XLinkStream>(connection, REPLAY_UPLOAD_STREAM, device::XLINK_USB_BUFFER_MAX_SIZE);
            }
            writeUploadStream(*pimpl->replayUploadStream, bytes);
        } catch(...) {
            writeError = std::current_exception();
        }
    });
    try {  // The device reads exactly bytes.size() from the stream, also when its file write fails, so the writer always finishes
        pimpl->rpcCallCheckedVoid(std::chrono::milliseconds(0),
                                  "replayCacheWriteStream",
                                  hash,
                                  filename,
                                  offset,
                                  static_cast<std::uint64_t>(bytes.size()),
                                  std::string(REPLAY_UPLOAD_STREAM));
    } catch(...) {
        writer.join();
        if(writeError) pimpl->replayUploadStream.reset();
        throw;
    }
    writer.join();
    if(writeError) {
        pimpl->replayUploadStream.reset();
        std::rethrow_exception(writeError);
    }
}

void DeviceReplayCache::commit(DeviceBase& device, const std::string& hash) {
    device.pimpl->rpcCallCheckedVoid("replayCacheCommit", hash);
}

void DeviceReplayCache::abort(DeviceBase& device, const std::string& hash) {
    device.pimpl->rpcCallCheckedVoid("replayCacheAbort", hash);
}

void DeviceReplayCache::release(DeviceBase& device, const std::vector<std::string>& keys) {
    for(const auto& key : keys) {  // NanoRPC treats a two-string vector as a JSON object, so each key is released alone.
        device.pimpl->rpcCallCheckedVoid("replayCacheRelease", std::vector<std::string>{key});
    }
}

std::tuple<int, int, double> DeviceReplayCache::sourceSize(DeviceBase& device, const std::string& absolutePath) {
    requireRvc4(device, "Replay cache");
    return device.pimpl->rpcCallChecked<std::tuple<int, int, double>>("replayCacheSourceSize", absolutePath);
}

}  // namespace dai
