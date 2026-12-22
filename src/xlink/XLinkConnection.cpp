#include "xlink/XLinkConnection.hpp"

#include <XLink/XLink.h>

#include <algorithm>
#include <array>
#include <cassert>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <thread>
#include <vector>

#include "depthai/utility/Initialization.hpp"
#include "utility/Environment.hpp"
#include "utility/Platform.hpp"
#include "utility/spdlog-fmt.hpp"
#include "xlink/XLinkTimeouts.hpp"
extern "C" {
#include <XLink/XLinkLog.h>
}

#include "spdlog/details/os.h"
#include "spdlog/fmt/chrono.h"
#include "spdlog/spdlog.h"
#include "utility/Logging.hpp"

namespace dai {

DeviceInfo::DeviceInfo(const deviceDesc_t& desc) {
    name = std::string(desc.name);
    deviceId = std::string(desc.mxid);
    state = desc.state;
    protocol = desc.protocol;
    platform = desc.platform;
    status = desc.status;
}

DeviceInfo::DeviceInfo(
    std::string name, std::string deviceId, XLinkDeviceState_t state, XLinkProtocol_t protocol, XLinkPlatform_t platform, XLinkError_t status)
    : name(std::move(name)), deviceId(std::move(deviceId)), state(state), protocol(protocol), platform(platform), status(status) {}

DeviceInfo::DeviceInfo(std::string deviceIdOrName) {
    if(deviceIdOrName.find(".") != std::string::npos) {  // A deviceId never contains a dot
        if(platform::isIPv4Address(deviceIdOrName)) {    // IPv4 means TCP_IP, never local SHDMEM; a USB path such as 1.2.1.4 is retried over USB
            protocol = X_LINK_TCP_IP;
        }
        name = std::move(deviceIdOrName);
        deviceId = "";
    } else {
        name = "";
        deviceId = std::move(deviceIdOrName);
    }
}

DeviceInfo DeviceInfo::local() {
    DeviceInfo info;
    info.state = X_LINK_BOOTED;
    info.protocol = X_LINK_LOCAL_SHDMEM;
    return info;
}

deviceDesc_t DeviceInfo::getXLinkDeviceDesc() const {
    deviceDesc_t desc = {};

    desc.mxid[sizeof(desc.mxid) - 1] = 0;
    strncpy(desc.mxid, deviceId.c_str(), sizeof(desc.mxid) - 1);
    desc.name[sizeof(desc.name) - 1] = 0;
    strncpy(desc.name, name.c_str(), sizeof(desc.name) - 1);

    desc.platform = platform;
    desc.protocol = protocol;
    desc.state = state;
    desc.status = status;

    return desc;
}

std::string DeviceInfo::getMxId() const {  // Kept for backward compatibility
    return deviceId;
}

std::string DeviceInfo::getDeviceId() const {
    return deviceId;
}

std::string DeviceInfo::toString() const {
    return fmt::format("DeviceInfo(name={}, deviceId={}, {}, {}, {}, {})",
                       name,
                       deviceId,
                       XLinkDeviceStateToStr(state),
                       XLinkProtocolToStr(protocol),
                       XLinkPlatformToStr(platform),
                       XLinkErrorToStr(status));
}

static XLinkProtocol_t getDefaultProtocol() {
    XLinkProtocol_t defaultProtocol = X_LINK_ANY_PROTOCOL;

    auto protocolStr = utility::getEnvAs<std::string>("DEPTHAI_PROTOCOL", "");

    std::transform(protocolStr.begin(), protocolStr.end(), protocolStr.begin(), ::tolower);
    if(protocolStr.empty() || protocolStr == "any") {
        defaultProtocol = X_LINK_ANY_PROTOCOL;
    } else if(protocolStr == "usb") {
        defaultProtocol = X_LINK_USB_VSC;
    } else if(protocolStr == "tcpip") {
        defaultProtocol = X_LINK_TCP_IP;
    } else if(protocolStr == "tcpshd") {
        defaultProtocol = X_LINK_TCP_IP_OR_LOCAL_SHDMEM;
    } else if(protocolStr == "shdmem") {
        defaultProtocol = X_LINK_LOCAL_SHDMEM;
    } else {
        logger::warn("Unsupported protocol specified");
    }

    return defaultProtocol;
}

static XLinkPlatform_t getDefaultPlatform() {
    XLinkPlatform_t defaultPlatform = X_LINK_ANY_PLATFORM;

    auto protocolStr = utility::getEnvAs<std::string>("DEPTHAI_PLATFORM", "");

    std::transform(protocolStr.begin(), protocolStr.end(), protocolStr.begin(), ::tolower);
    if(protocolStr.empty() || protocolStr == "any") {
        defaultPlatform = X_LINK_ANY_PLATFORM;
    } else if(protocolStr == "rvc2" || protocolStr == "myriadx") {
        defaultPlatform = X_LINK_MYRIAD_X;
    } else if(protocolStr == "rvc3") {
        defaultPlatform = X_LINK_RVC3;
    } else if(protocolStr == "rvc4") {
        defaultPlatform = X_LINK_RVC4;
    } else {
        logger::warn("Unsupported platform specified");
    }

    return defaultPlatform;
}

constexpr std::chrono::milliseconds XLinkConnection::WAIT_FOR_CONNECT_TIMEOUT;
constexpr std::chrono::milliseconds XLinkConnection::POLLING_DELAY_TIME;

std::chrono::milliseconds xlink::getBootupTimeout() {
    std::chrono::milliseconds timeout = DEFAULT_BOOTUP_TIMEOUT;
    const auto valstr = utility::getEnvAs<std::string>("DEPTHAI_BOOTUP_TIMEOUT", "");
    if(!valstr.empty()) {
        try {
            timeout = std::chrono::milliseconds{std::stoi(valstr)};
        } catch(const std::invalid_argument& e) {
            logger::warn("DEPTHAI_BOOTUP_TIMEOUT value invalid: {}", e.what());
        }
    }
    return timeout;
}

bool isInCommaSeparatedVar(const std::string& list, const std::string& value) {
    const std::string delimiter = ",";
    for(auto& val : utility::splitList(list, delimiter)) {
        if(val == value) {
            return true;
        }
    }
    return false;
}

std::vector<DeviceInfo> filterDevices(const std::vector<DeviceInfo>& deviceInfos, bool skipInvalidDevices = true) {
    auto allowedDeviceMxIds = utility::getEnvAs<std::string>("DEPTHAI_DEVICE_MXID_LIST", "");
    auto allowedDeviceIds = utility::getEnvAs<std::string>("DEPTHAI_DEVICE_ID_LIST", "");
    auto allowedDeviceNames = utility::getEnvAs<std::string>("DEPTHAI_DEVICE_NAME_LIST", "");
    std::vector<DeviceInfo> filteredEnvs;
    for(auto& info : deviceInfos) {
        bool allowedMxId = isInCommaSeparatedVar(allowedDeviceMxIds, info.getDeviceId()) || allowedDeviceMxIds.empty();
        bool allowedId = isInCommaSeparatedVar(allowedDeviceIds, info.getDeviceId()) || allowedDeviceIds.empty();
        bool allowedName = isInCommaSeparatedVar(allowedDeviceNames, info.name) || allowedDeviceNames.empty();
        if(allowedMxId && allowedId && allowedName) {
            filteredEnvs.push_back(info);
            logger::info("Adding device to the filtered list: {}", info.toString());
        } else {
            logger::info("Skipping device: {}", info.toString());
        }
    }
    std::vector<DeviceInfo> filtered;
    for(auto& info : filteredEnvs) {
        if(skipInvalidDevices) {
            if(info.status == X_LINK_SUCCESS) {
            } else if(info.status == X_LINK_INSUFFICIENT_PERMISSIONS) {
                logger::warn("Insufficient permissions to communicate with {} device having name \"{}\". Make sure udev rules are set",
                             XLinkDeviceStateToStr(info.state),
                             info.name);
                continue;
            } else {
                logger::warn("skipping {} device having name \"{}\" (status: {})", XLinkDeviceStateToStr(info.state), info.name, XLinkErrorToStr(info.status));
                continue;
            }
        }
        filtered.push_back(info);
    }

    return filtered;
}

std::vector<DeviceInfo> XLinkConnection::getAllConnectedDevices(XLinkDeviceState_t state, bool skipInvalidDevices, int timeoutMs) {
    return getAllConnectedDevicesUntil(state, skipInvalidDevices, timeoutMs, std::nullopt);
}

std::vector<DeviceInfo> XLinkConnection::getAllConnectedDevicesUntil(XLinkDeviceState_t state,
                                                                     bool skipInvalidDevices,
                                                                     int timeoutMs,
                                                                     std::optional<std::chrono::steady_clock::time_point> deadline) {
    initialize();
    const auto searchTime = [timeoutMs, deadline] {
        if(!deadline) return timeoutMs;
        using namespace std::chrono;
        return static_cast<int>(
            std::clamp(duration_cast<milliseconds>(*deadline - steady_clock::now()), milliseconds::zero(), milliseconds(timeoutMs)).count());
    };

    std::vector<DeviceInfo> devices;
    std::vector<DeviceInfo> devicesFiltered;
    unsigned int numdev = 0;
    std::array<deviceDesc_t, 64> deviceDescAll = {};
    deviceDesc_t suitableDevice = {};
    suitableDevice.protocol = getDefaultProtocol();
    suitableDevice.platform = getDefaultPlatform();
    suitableDevice.state = state;

    auto status = XLinkFindAllSuitableDevices(suitableDevice, deviceDescAll.data(), static_cast<unsigned int>(deviceDescAll.size()), &numdev, searchTime());
    if(status != X_LINK_SUCCESS) {
        if(status != X_LINK_DEVICE_NOT_FOUND && !(deadline && status == X_LINK_TIMEOUT)) {
            throw std::runtime_error(fmt::format("Couldn't retrieve all connected devices - status {}", static_cast<int>(status)));
        }
        if(!deadline) return devices;
        numdev = 0;
    }

    for(unsigned i = 0; i < numdev; i++) {
        DeviceInfo info(deviceDescAll.at(i));
        devices.push_back(info);
    }

    devicesFiltered = filterDevices(devices, skipInvalidDevices);
    auto allowedDeviceNames = utility::getEnvAs<std::string>("DEPTHAI_DEVICE_NAME_LIST", "");
    auto splitList = utility::splitList(allowedDeviceNames, ",");
    bool allDevicesInEnvVarsFound = true;
    for(auto& name : splitList) {
        bool found = false;
        for(const auto& existingInfo : devices) {
            if(existingInfo.name == name) {
                found = true;
                break;
            }
        }
        if(!found) {
            allDevicesInEnvVarsFound = false;
            break;
        }
    }

    if(!devicesFiltered.empty() && allDevicesInEnvVarsFound) {  // If a device from the list is found, return it without further searching
        return devicesFiltered;
    }

    for(auto& name : splitList) {  // The search above does not find devices in other subnets
        const auto nameSearchTime = searchTime();
        if(deadline && nameSearchTime == 0) break;
        deviceDesc_t desc = suitableDevice;
        desc.name[sizeof(desc.name) - 1] = 0;
        strncpy(desc.name, name.c_str(), sizeof(desc.name) - 1);
        auto status = XLinkFindAllSuitableDevices(desc, deviceDescAll.data(), static_cast<unsigned int>(deviceDescAll.size()), &numdev, nameSearchTime);
        if(deadline && (status == X_LINK_DEVICE_NOT_FOUND || status == X_LINK_TIMEOUT)) continue;
        if(status != X_LINK_SUCCESS) throw std::runtime_error("Couldn't retrieve all connected devices while searching by name");
        for(unsigned i = 0; i < numdev; i++) {
            DeviceInfo info(deviceDescAll.at(i));
            Logging::getInstance().logger.debug("Found device by name: {}", info.toString());
            bool alreadyExists = false;
            for(const auto& existingInfo : devices) {
                if(existingInfo.getDeviceId() == info.getDeviceId()) {
                    alreadyExists = true;
                    break;
                }
            }
            if(!alreadyExists) {
                devices.push_back(info);
            }
        }
    }

    devicesFiltered = filterDevices(devices, skipInvalidDevices);
    return devicesFiltered;
}

std::tuple<bool, DeviceInfo> XLinkConnection::getFirstDevice(XLinkDeviceState_t state, bool skipInvalidDevice) {
    initialize();

    DeviceInfo devReq = {};
    devReq.protocol = getDefaultProtocol();
    devReq.platform = getDefaultPlatform();
    devReq.name = "";
    devReq.deviceId = "";
    devReq.state = state;

    deviceDesc_t desc = {};
    auto res = XLinkFindFirstSuitableDevice(devReq.getXLinkDeviceDesc(), &desc);
    if(res == X_LINK_SUCCESS) {
        if(skipInvalidDevice) {
            if(desc.status == X_LINK_SUCCESS) {
            } else if(desc.status == X_LINK_INSUFFICIENT_PERMISSIONS) {
                logger::warn("Insufficient permissions to communicate with {} device having name \"{}\". Make sure udev rules are set",
                             XLinkDeviceStateToStr(desc.state),
                             desc.name);
                return {false, {}};
            } else {
                logger::warn("skipping {} device having name \"{}\" (status: {})", XLinkDeviceStateToStr(desc.state), desc.name, XLinkErrorToStr(desc.status));
                return {false, {}};
            }
        }
        DeviceInfo info(desc);
        return {true, info};
    }
    return {false, {}};
}

std::tuple<bool, DeviceInfo> XLinkConnection::getDeviceById(const std::string& deviceId, XLinkDeviceState_t state, bool skipInvalidDevices) {
    initialize();

    DeviceInfo dev;
    dev.deviceId = deviceId;
    dev.state = state;

    deviceDesc_t desc = {};
    auto res = XLinkFindFirstSuitableDevice(dev.getXLinkDeviceDesc(), &desc);
    if(res == X_LINK_SUCCESS) {
        if(skipInvalidDevices) {
            if(desc.status == X_LINK_SUCCESS) {
            } else if(desc.status == X_LINK_INSUFFICIENT_PERMISSIONS) {
                logger::warn("Insufficient permissions to communicate with {} device having name \"{}\". Make sure udev rules are set",
                             XLinkDeviceStateToStr(desc.state),
                             desc.name);
                return {false, {}};
            } else {
                logger::warn("skipping {} device having name \"{}\" (status: {})", XLinkDeviceStateToStr(desc.state), desc.name, XLinkErrorToStr(desc.status));
                return {false, {}};
            }
        }
        return {true, DeviceInfo{desc}};
    }
    return {false, {}};
}

static bool isIpv4NameOnlyLookup(const DeviceInfo& deviceInfo) {  // A dotted quad can also be a USB port path (1.2.1.4): only it gets the USB retry
    return deviceInfo.protocol == X_LINK_TCP_IP && deviceInfo.deviceId.empty() && platform::isIPv4Address(deviceInfo.name);
}

XLinkError_t XLinkConnection::findFirstSuitableDevice(const DeviceInfo& deviceInfo, deviceDesc_t& foundDesc) {
    initialize();

    auto rc = XLinkFindFirstSuitableDevice(deviceInfo.getXLinkDeviceDesc(), &foundDesc);
    if(rc == X_LINK_SUCCESS || !isIpv4NameOnlyLookup(deviceInfo)) {
        return rc;
    }

    auto usbDesc = deviceInfo.getXLinkDeviceDesc();  // USB only: ANY would also match the local shared-memory device, whatever the name
    usbDesc.protocol = X_LINK_USB_VSC;
    logger::trace("No network device answered at \"{}\", retrying it as a USB port path", deviceInfo.name);
    return XLinkFindFirstSuitableDevice(usbDesc, &foundDesc);
}

DeviceInfo XLinkConnection::bootBootloader(const DeviceInfo& deviceInfo) {
    initialize();

    using namespace std::chrono;

    auto deviceDesc = deviceInfo.getXLinkDeviceDesc();

    XLinkError_t bootBootloaderError = XLinkBootBootloader(&deviceDesc);
    if(bootBootloaderError != X_LINK_SUCCESS) {
        throw std::runtime_error(fmt::format("Couldn't boot device to bootloader - {}", XLinkErrorToStr(bootBootloaderError)));
    }

    DeviceInfo deviceToWait = deviceInfo;
    deviceToWait.state = X_LINK_BOOTLOADER;

    auto descToWait = deviceToWait.getXLinkDeviceDesc();
    descToWait.nameHintOnly = true;  // The name can still change after the boot

    deviceDesc_t foundDeviceDesc = {};

    XLinkError_t rc;
    const auto bootupTimeout = xlink::getBootupTimeout();

    auto tstart = steady_clock::now();
    do {
        rc = XLinkFindFirstSuitableDevice(descToWait, &foundDeviceDesc);
        if(rc == X_LINK_SUCCESS) break;
        std::this_thread::sleep_for(POLLING_DELAY_TIME);
    } while(steady_clock::now() - tstart < bootupTimeout);

    if(rc != X_LINK_SUCCESS) {
        throw std::runtime_error(fmt::format("Failed to find device ({}), error message: {}", deviceToWait.toString(), convertErrorCodeToString(rc)));
    }

    return DeviceInfo(foundDeviceDesc);
}

XLinkConnection::XLinkConnection(const DeviceInfo& deviceDesc, std::vector<std::uint8_t> mvcmdBinary, XLinkDeviceState_t expectedState)
    : bootWithPath(false), mvcmd(std::move(mvcmdBinary)) {
    initialize();
    initDevice(deviceDesc, expectedState);
    std::vector<std::uint8_t>().swap(mvcmd);  // only the boot reads it; keeping it held 40 MiB per open device
}

XLinkConnection::XLinkConnection(const DeviceInfo& deviceDesc, std::filesystem::path mvcmdPath, XLinkDeviceState_t expectedState)
    : pathToMvcmd(std::move(mvcmdPath)) {
    initialize();
    if(!pathToMvcmd.empty()) {
        std::ifstream testStream(pathToMvcmd);
        if(!testStream.good()) throw std::runtime_error("Error path doesn't exist. Note: Environment variables in path are not expanded. (E.g. '~', '$PATH').");
    }
    initDevice(deviceDesc, expectedState);
}

XLinkConnection::XLinkConnection(const DeviceInfo& deviceDesc, XLinkDeviceState_t expectedState) : bootDevice(false) {
    initialize();
    initDevice(deviceDesc, expectedState);
}

bool XLinkConnection::isClosed() const {  // The result can be outdated at once: closed can change after the lock is released
    std::lock_guard<std::mutex> lock(closedMtx);
    return closed;
}

void XLinkConnection::close() {
    std::lock_guard<std::mutex> lock(closedMtx);
    if(closed) return;

    using namespace std::chrono;
    constexpr auto RESET_TIMEOUT = seconds(2);
    constexpr auto BOOTUP_SEARCH = seconds(5);

    if(deviceLinkId != -1 && rebootOnDestruction) {
        auto previousLinkId = deviceLinkId;

        auto ret = XLinkResetRemoteTimeout(deviceLinkId, duration_cast<milliseconds>(RESET_TIMEOUT).count());
        if(ret != X_LINK_SUCCESS) {
            logger::debug("XLinkResetRemoteTimeout returned: {}", XLinkErrorToStr(ret));
        }

        deviceLinkId = -1;

        // TODO(themarpe) - revisit for TCPIP protocol

        if(bootDevice) {
            auto t1 = steady_clock::now();
            bool found = false;
            do {
                DeviceInfo rebootingDeviceInfo;
                std::tie(found, rebootingDeviceInfo) = XLinkConnection::getDeviceById(deviceInfo.getDeviceId(), X_LINK_ANY_STATE, false);
                if(found) {
                    if(rebootingDeviceInfo.state == X_LINK_UNBOOTED || rebootingDeviceInfo.state == X_LINK_BOOTLOADER) {
                        break;
                    }
                }
            } while(!found && steady_clock::now() - t1 < BOOTUP_SEARCH);
        }

        logger::debug("XLinkResetRemote of linkId: ({})", previousLinkId);
    }

    closed = true;
}

XLinkConnection::~XLinkConnection() {
    close();
}

void XLinkConnection::setRebootOnDestruction(bool reboot) {
    rebootOnDestruction = reboot;
}

bool XLinkConnection::getRebootOnDestruction() const {
    return rebootOnDestruction;
}

bool XLinkConnection::bootAvailableDevice(const deviceDesc_t& deviceToBoot, const std::filesystem::path& pathToMvcmd) {
    auto firmware = platform::readBinaryFile(pathToMvcmd);
    return bootAvailableDevice(deviceToBoot, firmware);
}

bool XLinkConnection::bootAvailableDevice(const deviceDesc_t& deviceToBoot, std::vector<std::uint8_t>& mvcmd) {
    auto status = XLinkBootMemory(&deviceToBoot, mvcmd.data(), static_cast<unsigned long>(mvcmd.size()));
    return status == X_LINK_SUCCESS;
}

void XLinkConnection::initDevice(const DeviceInfo& deviceToInit, XLinkDeviceState_t expectedState) {
    assert(deviceLinkId == -1);

    XLinkError_t rc = X_LINK_ERROR;

    using namespace std::chrono;

    bootDevice = deviceToInit.state == X_LINK_UNBOOTED;

    DeviceInfo lastDeviceInfo = deviceToInit;

    std::chrono::milliseconds connectTimeout = WAIT_FOR_CONNECT_TIMEOUT;
    const std::chrono::milliseconds bootupTimeout = xlink::getBootupTimeout();

    const std::vector<std::pair<std::string, std::chrono::milliseconds*>> evars = {
        {"DEPTHAI_CONNECT_TIMEOUT", &connectTimeout},
    };

    for(auto ev : evars) {
        auto name = ev.first;
        auto valstr = utility::getEnvAs<std::string>(name, "");
        if(!valstr.empty()) {
            try {
                std::chrono::milliseconds value{std::stoi(valstr)};
                *ev.second = value;
            } catch(const std::invalid_argument& e) {
                logger::warn("{} value invalid: {}", name, e.what());
            }
        }
    }

    if(bootDevice) {
        DeviceInfo deviceToBoot = lastDeviceInfo;
        deviceToBoot.state = X_LINK_UNBOOTED;

        deviceDesc_t foundDeviceDesc = {};

        auto tstart = steady_clock::now();
        do {
            rc = findFirstSuitableDevice(deviceToBoot, foundDeviceDesc);
            if(rc == X_LINK_SUCCESS) break;
            std::this_thread::sleep_for(POLLING_DELAY_TIME);
        } while(steady_clock::now() - tstart < bootupTimeout);

        if(rc != X_LINK_SUCCESS) {
            throw std::runtime_error("Failed to find device (" + deviceToBoot.name + "), error message: " + convertErrorCodeToString(rc));
        }

        lastDeviceInfo = DeviceInfo(foundDeviceDesc);

        bool bootStatus;
        if(bootWithPath) {
            bootStatus = bootAvailableDevice(foundDeviceDesc, pathToMvcmd);
        } else {
            bootStatus = bootAvailableDevice(foundDeviceDesc, mvcmd);
        }
        if(!bootStatus) {
            throw std::runtime_error("Failed to boot device!");
        }
    }

    if(expectedState != X_LINK_ANY_STATE) {
        DeviceInfo bootedDeviceInfo = lastDeviceInfo;
        bootedDeviceInfo.state = expectedState;

        auto bootedDescInfo = bootedDeviceInfo.getXLinkDeviceDesc();
        bootedDescInfo.nameHintOnly = true;  // The name can still change after the boot

        logger::debug("Searching for booted device: {}, name used as hint only", bootedDeviceInfo.toString());

        deviceDesc_t foundDeviceDesc = {};
        auto tstart = steady_clock::now();
        do {
            rc = XLinkFindFirstSuitableDevice(bootedDescInfo, &foundDeviceDesc);
            if(rc == X_LINK_SUCCESS) break;
            std::this_thread::sleep_for(POLLING_DELAY_TIME);
        } while(steady_clock::now() - tstart < bootupTimeout);

        if(rc != X_LINK_SUCCESS) {
            throw std::runtime_error("Failed to find device after booting, error message: " + convertErrorCodeToString(rc));
        }

        lastDeviceInfo = DeviceInfo(foundDeviceDesc);
    }

    {
        XLinkHandler_t connectionHandler = {};
        auto desc = lastDeviceInfo.getXLinkDeviceDesc();
        connectionHandler.devicePath = desc.name;
        connectionHandler.protocol = lastDeviceInfo.protocol;

        auto tstart = steady_clock::now();
        do {
            if((rc = XLinkConnect(&connectionHandler)) == X_LINK_SUCCESS) break;
            std::this_thread::sleep_for(POLLING_DELAY_TIME);
        } while(steady_clock::now() - tstart < connectTimeout);

        if(rc != X_LINK_SUCCESS) {
            if(rc == X_LINK_INSUFFICIENT_PERMISSIONS) {
                throw std::runtime_error(
                    fmt::format("Insufficient permissions to communicate with {} device with name \"{}\". Make sure udev rules are set. Error: {}",
                                XLinkDeviceStateToStr(desc.state),
                                desc.name,
                                convertErrorCodeToString(rc)));
            } else if(rc == X_LINK_DEVICE_ALREADY_IN_USE) {
                throw std::runtime_error(fmt::format(
                    "Cannot connect to device with name \"{}\", it is used by another process. Error: {}", desc.name, convertErrorCodeToString(rc)));
            } else {
                throw std::runtime_error(fmt::format("Failed to connect to device with name \"{}\". Error: {}", desc.name, convertErrorCodeToString(rc)));
            }
        }

        deviceLinkId = connectionHandler.linkId;
        deviceInfo = lastDeviceInfo;
        deviceInfo.state = X_LINK_BOOTED;
        deviceInfo.protocol = connectionHandler.protocol;
    }
}

int XLinkConnection::getLinkId() const {
    return deviceLinkId;
}

DeviceInfo XLinkConnection::getDeviceInfo() const {
    return deviceInfo;
}

std::string XLinkConnection::convertErrorCodeToString(XLinkError_t errorCode) {
    return XLinkErrorToStr(errorCode);
}

ProfilingData XLinkConnection::getGlobalProfilingData() {
    ProfilingData data;
    XLinkProf_t prof;
    if(XLinkGetGlobalProfilingData(&prof) != X_LINK_SUCCESS) {
        throw std::runtime_error("Couldn't retrieve profiling data");
    }
    data.numBytesRead = prof.totalReadBytes;
    data.numBytesWritten = prof.totalWriteBytes;
    return data;
}

ProfilingData XLinkConnection::getProfilingData() {
    ProfilingData data;
    XLinkProf_t prof;
    if(XLinkGetProfilingData(deviceLinkId, &prof) != X_LINK_SUCCESS) {
        throw std::runtime_error("Couldn't retrieve profiling data");
    }
    data.numBytesRead = prof.totalReadBytes;
    data.numBytesWritten = prof.totalWriteBytes;
    return data;
}

}  // namespace dai
