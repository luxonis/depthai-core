#pragma once

#include <XLink/XLinkPublicDefines.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <list>
#include <mutex>
#include <string>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <vector>

#include "depthai/utility/ProfilingData.hpp"

namespace dai {

/**
 * Describes a connected device
 */
struct DeviceInfo {
    DeviceInfo() = default;
    DeviceInfo(std::string name, std::string deviceId, XLinkDeviceState_t state, XLinkProtocol_t protocol, XLinkPlatform_t platform, XLinkError_t status);
    /**
     * Creates a DeviceInfo by checking whether supplied parameter is a DeviceID or IP/USB name.
     * A dotted-quad name ("10.12.234.143") sets protocol TCP_IP, any other name keeps ANY_PROTOCOL.
     * See XLinkConnection::findFirstSuitableDevice for how a USB port path that looks like an
     * IPv4 address ("1.2.1.4") is still found.
     * @param deviceIdOrName Either DeviceId, IP Address or USB port name
     */
    explicit DeviceInfo(std::string deviceIdOrName);

    /**
     * DeviceInfo of the local device reachable over shared memory (a pipeline process
     * running on the device itself). Booted state and LOCAL_SHDMEM protocol are set,
     * so constructing a Device from it skips the network device search.
     */
    static DeviceInfo local();
    explicit DeviceInfo(const deviceDesc_t& desc);
    deviceDesc_t getXLinkDeviceDesc() const;
    [[deprecated("Use getDeviceId() instead")]] std::string getMxId() const;
    std::string getDeviceId() const;
    std::string toString() const;

    std::string name;
    std::string deviceId;
    XLinkDeviceState_t state = X_LINK_ANY_STATE;
    XLinkProtocol_t protocol = X_LINK_ANY_PROTOCOL;
    XLinkPlatform_t platform = X_LINK_ANY_PLATFORM;
    XLinkError_t status = X_LINK_SUCCESS;
};

/**
 * Represents connection between host and device over XLink protocol
 */
class XLinkConnection {
   public:
    /**
     * Returns information of all connected devices with given state
     *
     * @param state State which the devices should be in
     * @param skipInvalidDevices whether or not to skip over devices that cannot be successfully communicated with
     * @returns Vector of connected device information
     */
    [[deprecated("Use the std::chrono overload")]] static std::vector<DeviceInfo> getAllConnectedDevices(XLinkDeviceState_t state,
                                                                                                         bool skipInvalidDevices,
                                                                                                         int timeoutMs);

    /**
     * Returns information of all connected devices with given state
     *
     * @param state State which the devices should be in
     * @param skipInvalidDevices whether or not to skip over devices that cannot be successfully communicated with
     * @param timeout How long to search for devices
     * @returns Vector of connected device information
     */
    static std::vector<DeviceInfo> getAllConnectedDevices(
        XLinkDeviceState_t state = X_LINK_ANY_STATE,
        bool skipInvalidDevices = true,
        std::chrono::milliseconds timeout = std::chrono::milliseconds(XLINK_DEVICE_DEFAULT_SEARCH_TIMEOUT_MS));

    /**
     * Returns information of first device with given state
     * @param state State which the device should be in
     * @returns Device information
     */
    static std::tuple<bool, DeviceInfo> getFirstDevice(XLinkDeviceState_t state = X_LINK_ANY_STATE, bool skipInvalidDevices = true);

    /**
     * Finds a device by Device ID. Example: 14442C10D13EABCE00
     * @param deviceId Device ID which uniquely specifies a device
     * @param state Which state should the device be in
     * @param skipInvalidDevices Whether or not to skip devices that cannot be fully detected
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getDeviceById(const std::string& deviceId, XLinkDeviceState_t state = X_LINK_ANY_STATE, bool skipInvalidDevice = true);

    /**
     * Finds the first device matching the given DeviceInfo (a single XLink search pass).
     *
     * A name-only DeviceInfo whose dotted-quad name was read as an IPv4 address
     * (DeviceInfo(std::string) sets protocol TCP_IP) is retried as a USB port path
     * ("<bus>.<port>...", e.g. "1.2.1.4") when no network device answers, so a device
     * behind USB hubs stays reachable by its port path. Device ids, hostnames and any
     * other protocol are searched exactly as given.
     * @param deviceInfo Requirements the device has to match (name, deviceId, state, protocol, platform)
     * @param foundDesc Description of the found device, valid on X_LINK_SUCCESS
     * @returns X_LINK_SUCCESS if a device was found, X_LINK_DEVICE_NOT_FOUND otherwise
     */
    static XLinkError_t findFirstSuitableDevice(const DeviceInfo& deviceInfo, deviceDesc_t& foundDesc);

    /**
     * Tries booting the given device into bootloader state
     *
     * @param devInfo Information of device which it should boot into bootloader state
     * @returns New device information if successful
     */
    static DeviceInfo bootBootloader(const DeviceInfo& devInfo);

    /**
     * Get current accumulated profiling data
     *
     * @returns ProfilingData from the specific connection
     */
    static ProfilingData getGlobalProfilingData();

    XLinkConnection(const DeviceInfo& deviceDesc, std::vector<std::uint8_t> mvcmdBinary, XLinkDeviceState_t expectedState = X_LINK_BOOTED);
    XLinkConnection(const DeviceInfo& deviceDesc, std::filesystem::path pathToMvcmd, XLinkDeviceState_t expectedState = X_LINK_BOOTED);
    explicit XLinkConnection(const DeviceInfo& deviceDesc, XLinkDeviceState_t expectedState = X_LINK_BOOTED);

    ~XLinkConnection();

    void setRebootOnDestruction(bool reboot);
    bool getRebootOnDestruction() const;

    int getLinkId() const;

    /**
     * Get device information of this connection. The protocol reflects the actually
     * negotiated protocol (e.g. TCP_IP_OR_LOCAL_SHDMEM resolves to the transport in use).
     */
    DeviceInfo getDeviceInfo() const;

    /**
     * Explicitly closes xlink connection.
     * @note This function does not need to be explicitly called
     * as destructor closes the connection automatically
     */
    void close();

    /**
     * Is the connection already closed (or disconnected)
     *
     * @warning This function is thread-unsafe and may return outdated incorrect values. It is
     * only meant for use in simple single-threaded code. Well written code should handle
     * exceptions when calling any DepthAI apis to handle hardware events and multithreaded use.
     */
    bool isClosed() const;

    /**
     * Get current accumulated profiling data
     *
     * @returns ProfilingData from the specific connection
     */
    ProfilingData getProfilingData();

   private:
    friend struct XLinkReadError;
    friend struct XLinkWriteError;
    static bool bootAvailableDevice(const deviceDesc_t& deviceToBoot, const std::filesystem::path& pathToMvcmd);
    static bool bootAvailableDevice(const deviceDesc_t& deviceToBoot, std::vector<std::uint8_t>& mvcmd);
    static std::string convertErrorCodeToString(XLinkError_t errorCode);

    void initDevice(const DeviceInfo& deviceToInit, XLinkDeviceState_t expectedState = X_LINK_BOOTED);

    bool bootDevice = true;
    bool bootWithPath = true;
    std::filesystem::path pathToMvcmd;
    std::vector<std::uint8_t> mvcmd;

    bool rebootOnDestruction{true};

    int deviceLinkId = -1;

    DeviceInfo deviceInfo;

    mutable std::mutex closedMtx;
    bool closed{false};

    constexpr static std::chrono::milliseconds WAIT_FOR_CONNECT_TIMEOUT{5000};
    constexpr static std::chrono::milliseconds POLLING_DELAY_TIME{10};
};

}  // namespace dai
