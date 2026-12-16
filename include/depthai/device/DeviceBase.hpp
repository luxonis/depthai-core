#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <thread>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraFeatures.hpp"
#include "depthai/common/ChipTemperature.hpp"
#include "depthai/common/ConnectionInterface.hpp"
#include "depthai/common/CpuUsage.hpp"
#include "depthai/common/DeviceModelZoo.hpp"
#include "depthai/common/ExternalFrameSyncRoles.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/MemoryInfo.hpp"
#include "depthai/common/StereoPair.hpp"
#include "depthai/common/UsbSpeed.hpp"
#include "depthai/device/BoardConfig.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/device/CrashDump.hpp"
#include "depthai/device/DeviceGate.hpp"
#include "depthai/device/DeviceState.hpp"
#include "depthai/device/HealthCheck.hpp"
#include "depthai/device/Version.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/log/LogMessage.hpp"
#include "depthai/openvino/OpenVINO.hpp"
#include "depthai/pipeline/PipelineSchema.hpp"
#include "depthai/properties/GlobalProperties.hpp"
#include "depthai/utility/Pimpl.hpp"
#include "depthai/utility/ProfilingData.hpp"
#include "depthai/utility/RecordingStore.hpp"
#include "depthai/utility/ReplayCache.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
#include "depthai/xlink/XLinkStream.hpp"

namespace dai {

class Pipeline;
class PipelineImpl;
class CrashDumpManager;
/**
 * The core of depthai device for RAII, connects to device and maintains watchdog, timesync, ...
 */
class DeviceBase {
    friend class PipelineImpl;      // Needed for reconnections
    friend class CrashDumpManager;  // Needed for gate access during crash dump collection

   public:
    /// Default search time for constructors which discover devices. A device that still answers as held by a host (booted, as
    /// for a moment after its previous host exited) is waited for within this time before it is used as found; one that then
    /// stops answering is rebooting and gets the boot timeout (DEPTHAI_BOOTUP_TIMEOUT) on top.
    static constexpr std::chrono::seconds DEFAULT_SEARCH_TIME{10};
    /// Default rate at which system information is logged
    static constexpr float DEFAULT_SYSTEM_INFORMATION_LOGGING_RATE_HZ{1.0f};
    /// Default UsbSpeed for device connection
    static constexpr UsbSpeed DEFAULT_USB_SPEED{UsbSpeed::SUPER};
    /// Default Timesync period
    static constexpr std::chrono::milliseconds DEFAULT_TIMESYNC_PERIOD{5000};
    /// Default Timesync number of samples per sync
    static constexpr int DEFAULT_TIMESYNC_NUM_SAMPLES{10};
    /// Default Timesync packet interval randomness
    static constexpr bool DEFAULT_TIMESYNC_RANDOM{true};

    /**
     * Device specific configuration
     */
    struct Config {
        OpenVINO::Version version = OpenVINO::VERSION_UNIVERSAL;
        BoardConfig board;
        bool nonExclusiveMode = false;
        std::optional<LogLevel> outputLogLevel;
        std::optional<LogLevel> logLevel;

        /**
         * DANGEROUS: bypass the shared IR dot/flood power budget on RVC2 boards that enforce it, including certain EL2086 OAK-ToF variants.
         * Individual emitter current and duty-cycle limits still apply. This flag does not turn on the emitters or control ToF illumination.
         * The override lasts until firmware reboot. Requires supporting firmware; unsupported devices or firmware cause initialization to fail.
         * @warning Full dot and flood power can cause power instability and device crashes.
         */
        bool dangerousIrPowerOverride = false;
    };

    /**
     * @brief Get the Default Search Time for finding devices
     *
     * @returns Default search time in milliseconds
     */
    static std::chrono::milliseconds getDefaultSearchTime();

    /**
     * Waits for any available device with a timeout
     *
     * @param timeout duration of time to wait for the any device
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getAnyAvailableDevice(std::chrono::milliseconds timeout);

    /**
     * Gets any available device
     *
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getAnyAvailableDevice();

    /**
     * Waits for any available device with a timeout
     *
     * @param timeout duration of time to wait for the any device
     * @param cb callback function called between pooling intervals
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getAnyAvailableDevice(std::chrono::milliseconds timeout, const std::function<void()>& cb);

    /**
     * Gets first available device. Device can be either in XLINK_UNBOOTED or XLINK_BOOTLOADER state
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getFirstAvailableDevice(bool skipInvalidDevice = true);

    /**
     * Finds a device by Device ID. Example: 14442C10D13EABCE00
     * @param deviceId Device ID which uniquely specifies a device
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getDeviceById(const std::string& deviceId);

    /**
     * Resolves a device from an IP address, name, or device ID without connecting to it.
     * @param deviceIdOrName IP address, name, or device ID of the target device
     * @returns Tuple of bool and DeviceInfo. Bool specifies if device was found. DeviceInfo specifies the found device
     */
    static std::tuple<bool, DeviceInfo> getDeviceByIdOrName(const std::string& deviceIdOrName);

    /**
     * Resolves a device from an IP address, name, or device ID without connecting to it
     * and returns whether the resolved device is in setup mode.
     * @param deviceIdOrName IP address, name, or device ID of the target device
     * @returns std::nullopt if the device could not be resolved, otherwise true if the resolved
     * device is in X_LINK_GATE_SETUP state and false otherwise
     */
    static std::optional<bool> isInSetupMode(const std::string& deviceIdOrName);

    /**
     * Returns all available devices
     * @returns Vector of available devices
     */
    static std::vector<DeviceInfo> getAllAvailableDevices();

    /**
     * Returns information of all connected devices.
     * The devices could be both connectable as well as already connected to devices.
     *
     * @returns Vector of connected device information
     */
    static std::vector<DeviceInfo> getAllConnectedDevices();

    /**
     * Gets device firmware binary for a specific OpenVINO version
     * @param usb2Mode USB2 mode firmware
     * @param version Version of OpenVINO which firmware will support
     * @returns Firmware binary
     */
    static std::vector<std::uint8_t> getEmbeddedDeviceBinary(bool usb2Mode, OpenVINO::Version version = OpenVINO::VERSION_UNIVERSAL);

    /**
     * Gets device firmware binary for a specific configuration
     * @param config FW with applied configuration
     * @returns Firmware binary
     */
    static std::vector<std::uint8_t> getEmbeddedDeviceBinary(const Config& config);

    /**
     * Get current global accumulated profiling data
     *
     * @returns ProfilingData from all devices
     */
    static ProfilingData getGlobalProfilingData();

    /**
     * Performs a device health check.
     *
     * The function connects to the supplied device, gathers device
     * properties, and runs a short diagnostic pipeline for the checks enabled
     * in the config.
     *
     * @param devInfo DeviceInfo which specifies which device to check
     * @param config Health-check steps to execute
     * @returns HealthCheckMetrics with per-check pass/fail status and measured values
     */
    static HealthCheckMetrics performHealthCheck(const DeviceInfo& devInfo, const HealthCheckConfig& config);

    /**
     * Performs a device health check
     *
     * @param devInfo DeviceInfo which specifies which device to check
     * @param config Health-check steps to execute
     * @param shouldStop stop function called in between runs. Return true to stop the health check
     * @returns HealthCheckMetrics collected until the check completed or stopped. Steps that did not run are NOT_RUN
     */
    static HealthCheckMetrics performHealthCheck(const DeviceInfo& devInfo, const HealthCheckConfig& config, const std::function<bool()>& shouldStop);

    /**
     * Connects to any available device with a DEFAULT_SEARCH_TIME timeout.
     * Uses OpenVINO version OpenVINO::VERSION_UNIVERSAL
     */
    DeviceBase();

    /**
     * Connects to device
     * @param maxUsbSpeed Maximum allowed USB speed
     */
    DeviceBase(UsbSpeed maxUsbSpeed);

    /**
     * Connects to device specified by devInfo.
     * @param devInfo DeviceInfo which specifies which device to connect to
     * @param maxUsbSpeed Maximum allowed USB speed
     */
    DeviceBase(const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed);

    /**
     * Connects to device specified by devInfo.
     * @param devInfo DeviceInfo which specifies which device to connect to
     * @param pathToCmd Path to custom device firmware
     */
    DeviceBase(const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd);

    /**
     * Connects to any available device with custom config.
     * @param config Device custom configuration to boot with
     */
    explicit DeviceBase(const Config& config);

    /**
     * Connects to device 'devInfo' with custom config.
     * @param config Device custom configuration to boot with
     * @param devInfo DeviceInfo which specifies which device to connect to
     */
    DeviceBase(const Config& config, const DeviceInfo& devInfo);

    /**
     * Connects to any available device with a DEFAULT_SEARCH_TIME timeout.
     * Uses OpenVINO version OpenVINO::VERSION_UNIVERSAL
     *
     * @param devInfo DeviceInfo which specifies which device to connect to
     */
    explicit DeviceBase(const DeviceInfo& devInfo);

    /**
     * Connects to any available device with a DEFAULT_SEARCH_TIME timeout.
     * Uses OpenVINO version OpenVINO::VERSION_UNIVERSAL
     *
     * @param nameOrDeviceId Creates DeviceInfo with nameOrDeviceId to connect to
     */
    DeviceBase(std::string nameOrDeviceId);

    /**
     * Connects to any available device with a DEFAULT_SEARCH_TIME timeout.
     * Uses OpenVINO version OpenVINO::VERSION_UNIVERSAL
     *
     * @param nameOrDeviceId Creates DeviceInfo with nameOrDeviceId to connect to
     * @param maxUsbSpeed Maximum allowed USB speed
     */
    DeviceBase(std::string nameOrDeviceId, UsbSpeed maxUsbSpeed);

    /**
     * Connects to device specified by devInfo.
     * @param config Config with which the device will be booted with
     * @param maxUsbSpeed Maximum allowed USB speed
     */
    DeviceBase(const Config& config, UsbSpeed maxUsbSpeed);

    /**
     * Connects to any available device with a DEFAULT_SEARCH_TIME timeout.
     * @param config Config with which the device will be booted with
     * @param pathToCmd Path to custom device firmware
     */
    DeviceBase(const Config& config, const std::filesystem::path& pathToCmd);

    /**
     * Connects to device specified by devInfo.
     * @param config Config with which the device will be booted with
     * @param devInfo DeviceInfo which specifies which device to connect to
     * @param maxUsbSpeed Maximum allowed USB speed
     */
    DeviceBase(const Config& config, const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed);

    /**
     * Connects to device specified by devInfo.
     * @param config Config with which the device will be booted with
     * @param devInfo DeviceInfo which specifies which device to connect to
     * @param pathToCmd Path to custom device firmware
     * @param dumpOnly If true only the minimal connection is established to retrieve the crash dump
     */
    DeviceBase(const Config& config, const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd, bool dumpOnly = false);

    /**
     * Device destructor
     * @note In the destructor of the derived class, remember to call close()
     */
    virtual ~DeviceBase();

    /**
     * @brief Get the platform of the connected device
     * @return Platform Platform enum
     */
    Platform getPlatform() const;

    /**
     * @brief Get the platform of the connected device as string
     * @return std::string String representation of Platform
     */
    std::string getPlatformAsString() const;

    /**
     * Get the transport protocol of the connected device.
     *
     * @return XLink protocol in use, such as X_LINK_USB_VSC or X_LINK_TCP_IP.
     */
    XLinkProtocol_t getProtocol() const;

    /**
     * Gets Bootloader version if it was booted through Bootloader
     *
     * @returns DeviceBootloader::Version if booted through Bootloader or none otherwise
     */
    std::optional<Version> getBootloaderVersion();

    /**
     * Gets the original OS version string cached when the connection was established.
     * The cache is refreshed on reconnect and remains available after close.
     * If the connection-time read failed, retries the read and propagates any error.
     *
     * @returns OS version string, or an empty string for unsupported devices
     */
    std::string getOSVersion();

    /**
     * Checks if devices pipeline is already running
     *
     * @returns True if running, false otherwise
     */
    bool isPipelineRunning();

    /**
     * Starts the execution of a given pipeline
     * @param pipeline OpenVINO version of the pipeline must match the one which the device was booted with.
     *
     * @returns True if pipeline started, false otherwise
     */
    bool startPipeline(const Pipeline& pipeline);

    /**
     * Sets the devices logging severity level. This level affects which logs are transferred from device to host.
     *
     * @param level Logging severity
     */
    void setLogLevel(LogLevel level);

    /**
     * Sets the logging severity level for a specific node with a given ID.
     *
     * @param id Node ID
     * @param level Logging severity
     */
    void setNodeLogLevel(int64_t id, LogLevel level);

    /**
     * Gets current logging severity level of the device.
     *
     * @returns Logging severity level
     */
    LogLevel getLogLevel();

    /**
     * Gets the logging severity level for a specific node with a given ID.
     *
     * @param id Node ID
     * @returns Logging severity level
     */
    LogLevel getNodeLogLevel(int64_t id);

    /**
     * Sets properties for the device.
     *
     * @param properties DeviceProperties struct with properties to set. Only properties which are supported by the device and have different values than
     * current ones will be applied. Some properties are only applied before starting the pipeline.
     */
    void setProperties(const DeviceProperties& properties);

    /**
     * Gets current properties set on the device. Some properties might be not supported by the device, in that case they will have default values.
     *
     * @returns  DeviceProperties struct with current device properties
     */
    DeviceProperties getProperties();

    /**
     * Sets the camera tuning blob for the device.
     *
     * @param uri URI of the tuning blob retrieved using the asset manager
     * @param size size of the tuning blob in bytes
     */
    void setCameraTuningBlob(const std::string& uri, uint32_t size);

    /**
     * Sets the camera socket specific tuning blobs for the device.
     *
     * @param blobs Unordered map of CameraBoardSocket to pair of URI and size of the tuning blob in bytes. The URI should be retrieved using the asset manager
     */
    void setCameraSocketTuningBlobs(const std::unordered_map<CameraBoardSocket, std::pair<std::string, uint32_t>>& blobs);

    /**
     * Sets the camera socket specific tuning blob for the device.
     *
     * @param socket CameraBoardSocket for which the tuning blob will be set
     * @param uri URI of the tuning blob retrieved using the asset manager
     * @param size size of the tuning blob in bytes
     */
    void setCameraSocketTuningBlob(CameraBoardSocket socket, const std::string& uri, uint32_t size);

    /**
     * Sets the chunk size for splitting device-sent XLink packets. A larger value could
     * increase performance, and 0 disables chunking. A negative value is ignored.
     * Device defaults are configured per protocol, currently 64*1024 for both USB and Ethernet.
     *
     * @param sizeBytes XLink chunk size in bytes
     */
    void setXLinkChunkSize(int sizeBytes);

    /**
     * Gets current XLink chunk size.
     *
     * @returns XLink chunk size in bytes
     */
    int getXLinkChunkSize();

    /**
     * Gets the current Ethernet link speed in Mbps.
     *
     * @returns Ethernet link speed in Mbps
     */
    int getEthernetLinkSpeed();

    /**
     * Gets whether the current Ethernet link is full duplex.
     *
     * @returns 1 for full duplex, 0 otherwise
     */
    int getEthernetLinkDuplex();

    /**
     * Get the physical eMMC capacity in bytes on RVC2.
     * Enable eMMC with Config::board.emmc before opening the device.
     * @returns Capacity in bytes, or 0 if eMMC is unavailable or not initialized.
     */
    int64_t getEmmcMemorySize();

    /**
     * Get the NOR flash capacity in bytes on RVC2, or 0 if no chip answers.
     */
    uint64_t getFlashMemorySize();

    /**
     * Read the NOR flash on RVC2.
     * @throws std::runtime_error if the read fails
     */
    std::vector<uint8_t> flashRead(uint32_t size, uint32_t offset = 0);

    /**
     * Write the NOR flash on RVC2. The device keeps the bytes around the written range and verifies the result.
     * @throws std::runtime_error if the write or the verification fails
     */
    void flashWrite(const std::vector<uint8_t>& data, uint32_t offset = 0);

    /**
     * Write the header that boots the bootloader from NOR flash on RVC2. Keeps a bootloader that is already there.
     * @throws std::runtime_error if flashing fails
     */
    void flashBootHeader();

    /**
     * Write the header that makes an RVC2 device without a bootloader boot over USB.
     * @throws std::runtime_error if flashing fails
     */
    void flashUsbRecoveryBootHeader();

    /**
     * Sets the size of the SIPP buffer on the device.
     *
     * @param sizeBytes SIPP buffer size in bytes. Device default is 18 * 1024 bytes
     */
    void setSippBufferSize(int sizeBytes);

    /**
     * Sets the size of the SIPP DMA buffer on the device.
     *
     * @param sizeBytes SIPP DMA buffer size in bytes. Device default is 16 * 1024 bytes
     */
    void setSippDmaBufferSize(int sizeBytes);

    /**
     * Sets the maximum transmission rate for the XLink connection on device side,
     * using a simple token bucket algorithm. Useful for bandwidth throttling
     *
     * @param maxRateBytesPerSecond Rate limit in Bytes/second
     * @param burstSize Size in Bytes for how much to attempt to send once, 0 = auto
     * @param waitUs Time in microseconds to wait for replenishing tokens, 0 = auto
     */
    void setXLinkRateLimit(int maxRateBytesPerSecond, int burstSize = 0, int waitUs = 0);

    /**
     * Get the Device Info object o the device which is currently running
     *
     * @return DeviceInfo of the current device in execution
     */
    DeviceInfo getDeviceInfo() const;

    /**
     * State of this device from the point of view of the pipeline it belongs to: RUNNING while
     * connected, DISCONNECTED / RECONNECTING while a lost connection is being re-established and
     * FAILED once the device is gone for good. RUNNING for a device that is not part of a pipeline.
     * Safe to call from any thread, including node threads.
     */
    DeviceState getDeviceState() const;

    /**
     * Get device name if available
     * @returns device name or empty string if not available
     */
    std::string getDeviceName();

    /**
     * Get product name if available
     * @returns product name or empty string if not available
     */
    std::string getProductName();

    /**
     * Get MxId of device
     *
     * @returns MxId of connected device
     */
    [[deprecated("Use getDeviceId() instead")]] std::string getMxId();

    /**
     * Get DeviceId of device
     *
     * The ID is read from the device on the first call and cached. After close(), the cached ID is returned if it
     * was read before; otherwise the call throws. Use getDeviceInfo().getDeviceId() for an ID that does not need a connection.
     *
     * @returns DeviceId of connected device
     */
    std::string getDeviceId();

    std::string getTemporaryTelemetryDeviceId() const;
    std::optional<std::string> getActiveTelemetryPipelineId() const;

    /**
     * Sets logging level which decides printing level to standard output.
     * If lower than setLogLevel, no messages will be printed
     *
     * @param level Standard output printing severity
     */
    void setLogOutputLevel(LogLevel level);

    /**
     * Gets logging level which decides printing level to standard output.
     *
     * @returns Standard output printing severity
     */
    LogLevel getLogOutputLevel();

    /**
     * Sets the intensity of the IR Laser Dot Projector. Limits: up to 765mA at 30% frame time duty cycle when exposure time is longer than 30% frame time.
     * Otherwise, duty cycle is 100% of exposure time, with current increased up to max 1200mA to make up for shorter duty cycle.
     * The duty cycle is controlled by `left` camera STROBE, aligned to start of exposure.
     * The emitter is turned off by default
     *
     * @param intensity Intensity on range 0 to 1, that will determine brightness. 0 or negative to turn off
     * @param mask Optional mask to modify only Left (0x1) or Right (0x2) sides on OAK-D-Pro-W-DEV
     * @returns True on success, false if not found or other failure
     */
    bool setIrLaserDotProjectorIntensity(float intensity, int mask = -1);

    /**
     * Sets the intensity of the IR Flood Light. Limits: Intensity is directly normalized to 0 - 1500mA current.
     * The duty cycle is 30% when exposure time is longer than 30% frame time. Otherwise, duty cycle is 100% of exposure time.
     * The duty cycle is controlled by the `left` camera STROBE, aligned to start of exposure.
     * The emitter is turned off by default
     *
     * @param intensity Intensity on range 0 to 1, that will determine brightness, 0 or negative to turn off
     * @param mask Optional mask to modify only Left (0x1) or Right (0x2) sides on OAK-D-Pro-W-DEV
     * @returns True on success, false if not found or other failure
     */
    bool setIrFloodLightIntensity(float intensity, int mask = -1);

    /**
     * Retrieves detected IR laser/LED drivers.
     *
     * @returns Vector of tuples containing: driver name, I2C bus, I2C address.
     * For OAK-D-Pro it should be `[{"LM3644", 2, 0x63}]`
     */
    std::vector<std::tuple<std::string, int, int>> getIrDrivers();

    /**
     * Lists recordings in the RVC4 device store.
     * Names, sizes, creation time in milliseconds since the epoch, whether every node closed its files,
     * and the absolute path of each recording directory on the device.
     * @throws std::runtime_error when the device is not RVC4.
     */
    std::vector<RecordingInfo> listRecordings();

    /**
     * Copies one device recording into `<hostDir>/<name>/`.
     * `hostDir` must already exist. The destination directory must not.
     * A partial copy deletes the destination directory that this call created.
     * @throws std::invalid_argument when the name fails the record name rules.
     * @throws std::runtime_error when the device is not RVC4, the recording is missing or in use, or the copy fails.
     */
    void downloadRecording(const std::string& name, const std::filesystem::path& hostDir);

    /**
     * Deletes one recording from the RVC4 device store.
     * @throws std::invalid_argument when the name fails the record name rules.
     * @throws std::runtime_error when the device is not RVC4, or the recording is missing or in use.
     */
    void deleteRecording(const std::string& name);

    /**
     * Asks the device to close record nodes and mark recordings as not in use before a download.
     * Pipeline stop calls this once per device. A missing firmware method throws, and stop logs that error.
     * @throws std::runtime_error when the device is not RVC4 or the device call fails.
     */
    void prepareRecordingDownload();

    /**
     * Reads the RVC4 replay cache. Firmware implements the call. A missing method throws.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    ReplayCacheInfo getReplayCacheInfo();

    /**
     * Sets the RVC4 replay-cache limit in bytes. The new limit removes nothing by itself.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void setReplayCacheLimit(std::uint64_t bytes);

    /**
     * Removes RVC4 replay-cache entries that are not in use.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void clearReplayCache();

    /**
     * Looks up one source hash in the RVC4 replay cache.
     * @return present, device path, and size in bytes.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    std::tuple<bool, std::string, std::uint64_t> replayCacheQuery(const std::string& hash);

    /**
     * Starts an upload of `totalBytes` for `hash`. An interrupted upload leaves no entry.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void replayCacheBegin(const std::string& hash, std::uint64_t totalBytes);

    /**
     * Acquires a cached RVC4 file or reserves space for its upload.
     * @param hash Lowercase SHA-1 of the file bytes.
     * @param totalBytes Exact file size.
     * @return Cache hit, destination device path, and file size.
     * On a miss the path becomes usable after replayCacheCommit. A hit or
     * successful commit owns one hold, released by replayCacheRelease after use.
     * @throws std::runtime_error when the source cannot fit or the RPC is unavailable.
     */
    std::tuple<bool, std::string, std::uint64_t> replayCachePrepareFile(const std::string& hash, std::uint64_t totalBytes);

    /**
     * Acquires an RVC4 directory source or starts its upload using direct filenames and byte sizes.
     * The content hash covers sorted filenames, a zero byte after each name, and file contents.
     * @param hash Lowercase SHA-1 of the directory contents.
     * @param files Filenames and exact file sizes; nested paths and links are not accepted.
     * @return Cache hit, destination device path, and total file bytes.
     * On a miss the path becomes usable after replayCacheCommit.
     * A hit or successful commit owns one hold, released by replayCacheRelease after use.
     * @throws std::runtime_error when the manifest is invalid or the upload cannot fit in the cache.
     */
    std::tuple<bool, std::string, std::uint64_t> replayCacheBeginDirectory(const std::string& hash, const std::map<std::string, std::uint64_t>& files);

    /**
     * Writes one chunk of an upload. The bytes go over one XLink stream; firmware without stream support gets 1 MiB calls.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void replayCacheWrite(const std::string& hash, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);

    /**
     * Writes an ordered chunk of a file declared by replayCacheBeginDirectory.
     * @param hash Content hash of the pending directory upload.
     * @param filename Direct filename declared in its manifest.
     * @param offset Next byte offset in this file, starting at zero.
     * @param bytes File bytes. The bytes go over one XLink stream; firmware without stream support gets 1 MiB calls.
     * @throws std::runtime_error for an undeclared file, invalid offset, or a write failure.
     */
    void replayCacheWriteFile(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);

    /**
     * Finishes an upload after the hash matches.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void replayCacheCommit(const std::string& hash);

    /**
     * Drops an unfinished upload so it does not become a cache entry.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void replayCacheAbort(const std::string& hash);

    /**
     * Drops cache holds for the given keys. New non-persistent entries are removed
     * after playback stops; completed uploads are retained if preparation failed before playback.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    void replayCacheRelease(const std::vector<std::string>& keys);

    /**
     * Reads the width, height, and fps of a source that is already on the device.
     * @throws std::runtime_error when the device is not RVC4 or the call fails.
     */
    std::tuple<int, int, double> replayCacheSourceSize(const std::string& absolutePath);

    /**
     * Retrieves current device state in a crash dump format.
     * It halts the device temporarily and might affect the running pipeline,
     * it's best to close the device after this operation.
     * Supported only on RVC2.
     */
    std::unique_ptr<CrashDump> getState();

    /**
     * Retrieves crash dump for debugging.
     * @param clearCrashDump Clear the cached crash dump on device after collection
     * @return Unique pointer to the CrashDump. Platform-specific crash dump payload may be empty if no crash dump is available.
     */
    std::unique_ptr<CrashDump> getCrashDump(bool clearCrashDump = true);

    /**
     * Retrieves whether the is crash dump stored on device or not.
     */
    bool hasCrashDump();

    /**
     * Get current accumulated profiling data
     *
     * @returns ProfilingData from the specific device
     */
    ProfilingData getProfilingData();

    /**
     * Add a callback for device logging. The callback will be called from a separate thread with the LogMessage being passed.
     *
     * @param callback Callback to call whenever a log message arrives
     * @returns Id which can be used to later remove the callback
     */
    int addLogCallback(const std::function<void(LogMessage)>& callback);

    /**
     * Removes a callback
     *
     * @param callbackId Id of callback to be removed
     * @returns True if callback was removed, false otherwise
     */
    bool removeLogCallback(int callbackId);

    /**
     * Sets rate of system information logging ("info" severity). Default 1Hz
     * If parameter is less or equal to zero, then system information logging will be disabled
     *
     * @param rateHz Logging rate in Hz
     */
    void setSystemInformationLoggingRate(float rateHz);

    /**
     * Gets current rate of system information logging ("info" severity) in Hz.
     *
     * @returns Logging rate in Hz
     */
    float getSystemInformationLoggingRate();

    /**
     * Get cameras that are connected to the device
     *
     * @returns Vector of connected cameras
     */
    std::vector<CameraBoardSocket> getConnectedCameras();

    /**
     * Get cameras that are connected to the device and support a given sensor type
     *
     * @param type Sensor type to filter by (e.g. CameraSensorType::COLOR)
     * @returns Vector of sockets of the connected cameras that support the given type
     */
    std::vector<CameraBoardSocket> getConnectedCameras(CameraSensorType type);

    /**
     * Get connection interfaces for device
     *
     * @returns Vector of connection type
     */
    std::vector<ConnectionInterface> getConnectionInterfaces();

    /**
     * Get cameras that are connected to the device with their features/properties
     *
     * @returns Vector of connected camera features
     */
    std::vector<CameraFeatures> getConnectedCameraFeatures();

    /**
     * Get stereo pairs based on the device type.
     *
     * @returns Vector of stereo pairs
     */
    std::vector<StereoPair> getStereoPairs();

    /**
     * Get stereo pairs taking into account the calibration and connected cameras.
     *
     * @note This method will always return a subset of `getStereoPairs`.
     *
     * @returns Vector of stereo pairs
     */
    std::vector<StereoPair> getAvailableStereoPairs();

    /**
     * Get sensor names for cameras that are connected to the device
     *
     * @returns Map/dictionary with camera sensor names, indexed by socket
     */
    std::unordered_map<CameraBoardSocket, std::string> getCameraSensorNames();

    /**
     * Get connected IMU type
     *
     * @returns IMU type, or an empty string if the device has no IMU
     */
    std::string getConnectedIMU();

    /**
     * Get connected IMU firmware version
     *
     * @returns IMU firmware version
     */
    dai::Version getIMUFirmwareVersion();

    /**
     * Get embedded IMU firmware version to which IMU can be upgraded
     *
     * @returns Get embedded IMU firmware version to which IMU can be upgraded.
     */
    dai::Version getEmbeddedIMUFirmwareVersion();

    /**
     * Starts IMU firmware update asynchronously only if IMU node is not running.
     * If current firmware version is the same as embedded firmware version then it's no-op. Can be overridden by forceUpdate parameter.
     * State of firmware update can be monitored using getIMUFirmwareUpdateStatus API.
     *
     * @param forceUpdate Force firmware update or not. Will perform FW update regardless of current version and embedded firmware version.
     *
     * @returns Returns whether firmware update can be started. Returns false if IMU node is started.
     */
    bool startIMUFirmwareUpdate(bool forceUpdate = false);

    /**
     * Get IMU firmware update status
     *
     * @returns Whether IMU firmware update is done and last firmware update progress as percentage.
     * return value true and 100 means that the update was successful
     * return value true and other than 100 means that the update failed
     */
    std::tuple<bool, float> getIMUFirmwareUpdateStatus();

    /**
     * Retrieves current DDR memory information from device
     *
     * @returns Used, remaining and total ddr memory
     */
    MemoryInfo getDdrMemoryUsage();

    /**
     * Retrieves current CMX memory information from device
     *
     * @returns Used, remaining and total cmx memory
     */
    MemoryInfo getCmxMemoryUsage();

    /**
     * Retrieves current CSS Leon CPU heap information from device
     *
     * @returns Used, remaining and total heap memory
     */
    MemoryInfo getLeonCssHeapUsage();

    /**
     * Retrieves current MSS Leon CPU heap information from device
     *
     * @returns Used, remaining and total heap memory
     */
    MemoryInfo getLeonMssHeapUsage();

    /**
     * Retrieves current chip temperature as measured by device
     *
     * @returns Temperature of various onboard sensors
     */
    ChipTemperature getChipTemperature();

    /**
     * Retrieves average CSS Leon CPU usage
     *
     * @returns Average CPU usage and sampling duration
     */
    CpuUsage getLeonCssCpuUsage();

    /**
     * Retrieves average MSS Leon CPU usage
     *
     * @returns Average CPU usage and sampling duration
     */
    CpuUsage getLeonMssCpuUsage();

    /**
     * Retrieves current Rss memory usage of the device process
     *
     * @returns Current Rss memory used
     */
    int64_t getProcessMemoryUsage();

    /**
     * Check if EEPROM is available
     *
     * @returns True if EEPROM is present on board, false otherwise
     */
    bool isEepromAvailable();

    /**
     * Check if EEPROM is available for a given CBA
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @returns True if EEPROM is present on board, false otherwise
     */
    bool isCBAEepromAvailable(CameraBoardSocket camSocket);

    /**
     * Check if Calibration is available on the device
     *
     * @returns True if calibration is present on device, false otherwise
     */
    bool isCalibrationAvailable();

    /**
     * Stores the Calibration and Device information to the Device EEPROM
     *
     * @param calibrationObj CalibrationHandler object which is loaded with calibration information.
     *
     * @return true on successful flash, false on failure
     */
    bool tryFlashCalibration(const CalibrationHandler& calibrationDataHandler);

    /**
     * Stores the Calibration and Device information to the CBA EEPROM
     *
     * @param calibrationObj CBACalibrationHandler object which is loaded with calibration information.
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return true on successful flash, false on failure
     */
    bool tryFlashCBACalibration(const CBACalibrationHandler& calibrationDataHandler, CameraBoardSocket camSocket);

    /**
     * Stores the Calibration and Device information to the Device EEPROM
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @param calibrationObj CalibrationHandler object which is loaded with calibration information.
     */
    void flashCalibration(const CalibrationHandler& calibrationDataHandler);

    /**
     * Stores the Calibration and Device information to the CBA EEPROM
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @param calibrationObj CBACalibrationHandler object which is loaded with calibration information.
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     * @warning Experimental feature. This API might change or be removed in a future release.
     */
    void flashCBACalibration(const CBACalibrationHandler& calibrationDataHandler, CameraBoardSocket camSocket);

    /**
     * Sets the Calibration at runtime. This is not persistent and will be lost after device reset.
     *
     * @throws std::runtime_error if failed to set the calibration
     * @param calibrationObj CalibrationHandler object which is loaded with calibration information.
     *
     */
    void setCalibration(const CalibrationHandler& calibrationDataHandler);

    /**
     * Sets the Calibration at runtime using EepromData. This is not persistent and will be lost after device reset.
     *
     * @throws std::runtime_error if failed to set the calibration
     * @param eepromData EepromData struct which contains the calibration information.
     *
     */
    void setCalibration(const std::optional<EepromData>& eepromData);

    /**
     * Sets the cross-device calibration graph at runtime. This is not persistent and will be lost after device reset.
     * The device re-validates the graph against its local calibration before applying it.
     *
     * @throws std::runtime_error if the device rejects the graph
     * @param graph Cross-device calibration edges, or std::nullopt to remove the graph
     */
    void setMultiDeviceCalibration(const std::optional<std::vector<MultiDeviceExtrinsics>>& graph);

    /**
     * Retrieves the CalibrationHandler shared pointer; If can not get calibration returns nullptr
     *
     * @returns The CalibrationHandler object containing the non-persistent calibration
     */
    std::shared_ptr<CalibrationHandler> tryGetCalibration();

    /**
     * Retrieves the CalibrationHandler object containing the non-persistent calibration
     *
     * @throws std::runtime_error if failed to get the calibration
     * @returns The CalibrationHandler object containing the non-persistent calibration
     */
    CalibrationHandler getCalibration();

    /**
     * Fetches the EEPROM data from the device and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @return The CalibrationHandler object containing the calibration currently flashed on device EEPROM
     */
    CalibrationHandler readCalibration();

    /**
     * Fetches the EEPROM data from the CBA and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return The CalibrationHandler object containing the calibration currently flashed on CBA EEPROM
     */
    CBACalibrationHandler readCBACalibration(CameraBoardSocket camSocket);

    /**
     * Fetches the EEPROM data from the device and loads it into CalibrationHandler object
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @throws std::runtime_error if no calibration is flashed
     * @return The CalibrationHandler object containing the calibration currently flashed on device EEPROM
     */
    CalibrationHandler readCalibration2();

    /**
     * Fetches the EEPROM data from the CBA and loads it into CalibrationHandler object
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error if no calibration is flashed
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return The CalibrationHandler object containing the calibration currently flashed on CBA EEPROM
     */
    CBACalibrationHandler readCBACalibration2(CameraBoardSocket camSocket);

    /**
     * Fetches the EEPROM data from the device and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @return The CalibrationHandler object containing the calibration currently flashed on device EEPROM
     */
    CalibrationHandler readCalibrationOrDefault();

    /**
     * Fetches the EEPROM data from the CBA and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     * @note This reads EEPROM contents directly and does not merge calibration data from other sources.
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return The CalibrationHandler object containing the calibration currently flashed on CBA EEPROM
     */
    CBACalibrationHandler readCBACalibrationOrDefault(CameraBoardSocket camSocket);

    /**
     * Factory reset EEPROM data if factory backup is available.
     *
     * @throws std::runtime_error If factory reset was unsuccessful
     */
    void factoryResetCalibration();

    /**
     * Factory reset EEPROM data of the CBA if factory backup is available.
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error If factory reset was unsuccessful
     * @warning Experimental feature. This API might change or be removed in a future release.
     */
    void factoryResetCBACalibration(CameraBoardSocket camSocket);

    /**
     * Stores the Calibration and Device information to the Device EEPROM in Factory area
     * To perform this action, correct env variable must be set
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @return True on successful flash, false on failure
     */
    void flashFactoryCalibration(const CalibrationHandler& calibrationHandler);

    /**
     * Stores the Calibration and Device information to the CBA EEPROM in Factory area
     * To perform this action, correct env variable must be set
     *
     * @param calibrationHandler CBACalibrationHandler
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return True on successful flash, false on failure
     */
    void flashFactoryCBACalibration(const CBACalibrationHandler& calibrationHandler, CameraBoardSocket camSocket);

    /**
     * Destructive action, deletes User area EEPROM contents
     * Requires PROTECTED permissions
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @return True on successful flash, false on failure
     */
    void flashEepromClear();

    /**
     * Destructive action, deletes User area EEPROM contents on CBA
     * Requires PROTECTED permissions
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return True on successful flash, false on failure
     */
    void flashCBAEepromClear(CameraBoardSocket camSocket);

    /**
     * Destructive action, deletes Factory area EEPROM contents
     * Requires FACTORY PROTECTED permissions
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @return True on successful flash, false on failure
     */
    void flashFactoryEepromClear();

    /**
     * Destructive action, deletes Factory area EEPROM contents on CBA
     * Requires FACTORY PROTECTED permissions
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error if failed to flash the calibration
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return True on successful flash, false on failure
     */
    void flashFactoryCBAEepromClear(CameraBoardSocket camSocket);

    /**
     * Fetches the EEPROM data from Factory area and loads it into CalibrationHandler object
     *
     * @throws std::runtime_error if no calibration is flashed
     * @return The CalibrationHandler object containing the calibration currently flashed on device EEPROM in Factory Area
     */
    CalibrationHandler readFactoryCalibration();

    /**
     * Fetches the CBA EEPROM data from Factory area and loads it into CalibrationHandler object
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @throws std::runtime_error if no calibration is flashed
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return The CalibrationHandler object containing the calibration currently flashed on CBA EEPROM in Factory Area
     */
    CBACalibrationHandler readFactoryCBACalibration(CameraBoardSocket camSocket);

    /**
     * Fetches the EEPROM data from Factory area and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     *
     * @return The CalibrationHandler object containing the calibration currently flashed on device EEPROM in Factory Area
     */
    CalibrationHandler readFactoryCalibrationOrDefault();

    /**
     * Fetches the CBA EEPROM data from Factory area and loads it into CalibrationHandler object
     * If no calibration is flashed, it returns default
     *
     * @param camSocket CameraBoardSocket of the CBA (Camera Board Assembly)
     *
     * @warning Experimental feature. This API might change or be removed in a future release.
     * @return The CalibrationHandler object containing the calibration currently flashed on CBA EEPROM in Factory Area
     */
    CBACalibrationHandler readFactoryCBACalibrationOrDefault(CameraBoardSocket camSocket);

    /**
     * Fetches the raw EEPROM data from User area
     *
     * @throws std::runtime_error if any error occurred
     * @returns Binary dump of User area EEPROM data
     */
    std::vector<std::uint8_t> readCalibrationRaw();

    /**
     * Fetches the raw EEPROM data from Factory area
     *
     * @throws std::runtime_error if any error occurred
     * @returns Binary dump of Factory area EEPROM data
     */
    std::vector<std::uint8_t> readFactoryCalibrationRaw();

    /**
     * Fetches the raw EEPROM data from the specified CCM (compact camera module).
     * Note: only certain CCMs (e.g. ToF) do have an EEPROM chip on-module
     *
     * @param socket CameraBoardSocket where the CCM is placed
     * @param size Size in bytes to read
     * @param offset Absolute offset in EEPROM memory to read from
     * @throws std::runtime_exception if any error occurred
     * @returns Binary dump of EEPROM data
     */
    std::vector<std::uint8_t> readCcmEepromRaw(CameraBoardSocket socket, int size, int offset = 0);

    /**
     * Writes the raw EEPROM data from the specified CCM (compact camera module).
     * Note: only certain CCMs (e.g. ToF) do have an EEPROM chip on-module
     * Requires FACTORY PROTECTED permissions
     *
     * @param socket CameraBoardSocket where the CCM is placed
     * @param data Data buffer to write
     * @param offset Absolute offset in EEPROM memory to read from
     * @throws std::runtime_exception if any error occurred
     */
    void writeCcmEepromRaw(CameraBoardSocket socket, std::vector<uint8_t> data, int offset = 0);

    /**
     * Retrieves USB connection speed
     *
     * @returns USB connection speed of connected device if applicable. Unknown otherwise.
     */
    UsbSpeed getUsbSpeed();

    /**
     * Checks if Neural Depth is supported on the device
     *
     * @returns True if supported, false otherwise
     */
    bool isNeuralDepthSupported();

    /**
     * Checks if a GPU is available on the device.
     *
     *
     * @note This is only meaningful on RVC4 platforms.
     * @returns True if supported, false otherwise
     */
    bool hasGPU();

    /**
     * Checks if GPUStereo is supported on the device.
     *
     * @note This is only meaningful on RVC4 platforms.
     * @returns True if supported, false otherwise
     */
    bool isGpuStereoSupported();

    /**
     * Returns the subset of device zoo models currently available on the device.
     *
     * @returns Supported device zoo models
     */
    std::vector<DeviceModelZoo> getSupportedDeviceModels();

    /**
     * Configures Timesync service on device. It keeps host and device clocks in sync
     * First time timesync is started it waits until the initial sync is completed
     * Afterwards the function changes the following parameters
     *
     * @param period Interval between timesync runs
     * @param numSamples Number of timesync samples per run which are used to compute a better value. Set to zero to disable timesync
     * @param random If true partial timesync requests will be performed at random intervals, otherwise at fixed intervals
     */
    void setTimesync(std::chrono::milliseconds period, int numSamples, bool random);

    /**
     * Enables or disables Timesync service on device. It keeps host and device clocks in sync.
     *
     * @param enable Enables or disables consistent timesyncing
     */
    void setTimesync(bool enable);

    /**
     * Explicitly closes connection to device.
     * @note This function does not need to be explicitly called
     * as destructor closes the device automatically
     */
    void close();

    /**
     * Is the device already closed (or disconnected)
     *
     * @warning This function is thread-unsafe and may return outdated incorrect values. It is
     * only meant for use in simple single-threaded code. Well written code should handle
     * exceptions when calling any DepthAI apis to handle hardware events and multithreaded use.
     */
    bool isClosed() const;

    /**
     * Register a callback that will be called when the device crashes.
     * The callback receives a shared pointer to the CrashDump, which can be modified
     * before it is stored. Only one callback can be registered at a time.
     *
     * @param callback Callback to call when a crash dump is collected
     */
    void registerCrashdumpCallback(std::function<void(std::shared_ptr<CrashDump>)> callback);

    /**
     * Removes the registered crash dump callback
     */
    void removeCrashdumpCallback();

    /**
     * Check if the device has crashed
     *
     * @returns True if the device has crashed (watchdog timeout detected), false otherwise
     */
    bool hasCrashed() const;

    /**
     * Crashes the device
     * @warning ONLY FOR TESTING PURPOSES, it causes an unrecoverable crash on the device
     */
    void crashDevice();

    /**
     * Sets connected camera features.
     * Used for holistic record and replay
     * @param features Vector of camera features to set
     * @param imu IMU type to set. "NONE" sets no IMU. On RVC4 an empty string keeps the detected IMU; on RVC2 it sets no IMU
     */
    void overrideCameraFeatures(const std::vector<CameraFeatures>& features, const std::string& imu = "");

    /**
     * Returns underlying XLinkConnection
     */
    std::shared_ptr<XLinkConnection> getConnection() {
        return connection;
    }

    /**
     * Returns underlying XLinkConnection
     */
    std::shared_ptr<const XLinkConnection> getConnection() const {
        return connection;
    }
    enum class ReconnectionStatus { RECONNECTED, RECONNECTING, RECONNECT_FAILED };
    /**
     * Sets max number of automatic reconnection attempts
     * @param maxAttempts Maximum number of reconnection attempts, 0 to disable reconnection
     * @param callBack Callback to be called when reconnection is attempted
     */
    void setMaxReconnectionAttempts(int maxAttempts, std::function<void(ReconnectionStatus)> callBack = nullptr);

    /**
     * Sets external frame sync role for the device.
     * The device applies the role during this call. Without a call, the device applies AUTO_DETECT when the pipeline starts.
     * The next pipeline start keeps the role of this call.
     * With AUTO_DETECT, a start with no call since the previous start checks the M8 connector state and the FSYNC pin again.
     * When the M8 connector is connected, AUTO_DETECT resolves to SLAVE.
     * A SLAVE waits up to 20 s at the pipeline start for the signal of a running MASTER on the other end of the cable, and the start fails without it.
     * While a pipeline runs, the call fails and changes nothing.
     * ISOLATED runs on-board frame sync and leaves the FSYNC pin free.
     * The FSYNC pin is unavailable when another owner holds it, or when the aux connector driver is not running.
     * With an unavailable pin, AUTO_DETECT runs ISOLATED, logs a warning with the reason, and returns true. MASTER and SLAVE fail.
     * MASTER, SLAVE, and ISOLATED also fail when the device cannot write the role to its frame sync controller.
     * MASTER and SLAVE also fail on a device without external frame sync.
     * When the latest call was a failed MASTER or SLAVE, the pipeline start throws the same error message.
     * When the FSYNC pin was unavailable, a later call succeeds once the pin is available.
     * Any failure of the frame sync controller itself lasts until the device closes.
     * Until then, MASTER, SLAVE, and ISOLATED fail without writing the role, and AUTO_DETECT still succeeds.
     * The error message then says that the frame sync controller failed earlier in this session, or that it could not be opened.
     * @param role External frame sync role to be set, AUTO_DETECT by default
     * @returns Tuple of bool and string. Bool specifies if role was set without failures. String is the error message describing the failure reason.
     * For a busy FSYNC pin, the message names the holder if the aux connector reports one, such as a process with its pid or a GPIO line with its consumer.
     */
    std::tuple<bool, std::string> setExternalFrameSyncRole(ExternalFrameSyncRole role = ExternalFrameSyncRole::AUTO_DETECT);

    /**
     * Gets external frame sync role for the device.
     * The device applies a role in setExternalFrameSyncRole() and when the pipeline starts. After that, returns the applied role: MASTER, SLAVE, or ISOLATED.
     * When the FSYNC pin was unavailable, returns ISOLATED, for AUTO_DETECT and for a failed MASTER or SLAVE.
     * When the device could not write the role to its frame sync controller, or has no external frame sync, returns the role as if the write had succeeded.
     * Before a role is applied, returns the role that AUTO_DETECT would choose from the M8 connector state, MASTER or SLAVE, without checking the FSYNC pin.
     * To get the applied role before the pipeline starts, call setExternalFrameSyncRole() first.
     * The next pipeline start keeps that role, so the role is final after setExternalFrameSyncRole() or after the start.
     * Every pipeline start keeps a MASTER, SLAVE, or ISOLATED role that was set.
     * With AUTO_DETECT and no setExternalFrameSyncRole() call since the previous start, the pipeline start decides the role again.
     * A change of the M8 connector state or the FSYNC pin before that start can then change the role.
     * @returns External frame sync role
     */
    ExternalFrameSyncRole getExternalFrameSyncRole();

    /**
     * Sets the relative external strobe limits.
     * Limits the strobe duty cycle, between 0 and 1, as a fraction of the whole period. 0 means always off, 1 means always on.
     * The rising edge of the strobe signal is always synced to end of exposure.
     * The falling edge of the strobe signal is then limited according to the min and max values.
     * Default values are 0.005 and 0.995
     * @param min Minimum strobe value
     * @param max Maximum strobe value
     * @returns Tuple of bool and string. Bool specifies if role was set without failures. String is the error message describing the failure reason.
     */
    std::tuple<bool, std::string> setExternalStrobeRelativeLimits(float min, float max);

    /**
     * Set whether the external strobe should be enabled.
     * External strobe signal is low for the duration of exposure, and high for the rest of the frame.
     * @param enable Enables or disables strobe
     */
    void setExternalStrobeEnable(bool enable);

    /**
     * Set which camera will control the external strobe exposure. Automaticaly enables external strobe.
     * External strobe signal is low for the duration of exposure, and high for the rest of the frame.
     * @param exposureMasterSocket CameraBoardSocket of the camera which will control the external strobe exposure
     */
    void setExternalStrobeEnable(dai::CameraBoardSocket exposureMasterSocket);

   protected:
    std::shared_ptr<XLinkConnection> connection;

    /**
     * Allows the derived classes to handle custom setup for starting the pipeline
     *
     * @param pipeline OpenVINO version of the pipeline must match the one which the device was booted with
     * @sa startPipeline
     * @note Remember to call this function in the overload to setup the communication properly
     *
     * @returns True if pipeline started, false otherwise
     */
    virtual bool startPipelineImpl(const Pipeline& pipeline);

    /**
     * Allows the derived classes to handle custom setup for gracefully stopping the pipeline
     *
     * @note Remember to call this function in the overload to setup the communication properly
     */
    virtual void closeImpl();

   protected:
    void init();
    void init(const std::filesystem::path& pathToCmd);
    void init(UsbSpeed maxUsbSpeed);
    void init(UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd);
    void init(const Pipeline& pipeline);
    void init(const Pipeline& pipeline, UsbSpeed maxUsbSpeed);
    void init(const Pipeline& pipeline, const std::filesystem::path& pathToCmd);
    void init(const Pipeline& pipeline, const DeviceInfo& devInfo);
    void init(const Pipeline& pipeline, const DeviceInfo& devInfo, bool usb2Mode);
    void init(const Pipeline& pipeline, const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed);
    void init(const Pipeline& pipeline, const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd);
    void init(const Pipeline& pipeline, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd);
    void init(const Config& config, UsbSpeed maxUsbSpeed, const std::filesystem::path& pathToMvcmd);
    void init(const Config& config, UsbSpeed maxUsbSpeed);
    void init(const Config& config, const std::filesystem::path& pathToCmd);
    void init(const Config& config, const DeviceInfo& devInfo, UsbSpeed maxUsbSpeed);
    void init(const Config& config, const DeviceInfo& devInfo, const std::filesystem::path& pathToCmd);

   private:
    std::vector<std::tuple<std::int64_t, std::vector<std::uint8_t>>> prepareRecordingDownloadWithStatus();
    void writeReplayCacheChunk(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);
    void init2(Config cfg, const std::filesystem::path& pathToMvcmd, bool hasPipeline, bool reconnect = false);
    void tryGetDevice();
    void startTelemetryLifecycle(bool reconnect);
    void stopTelemetryLifecycle();
    void telemetryEventLoop();
    struct PrevInfo {
        DeviceInfo deviceInfo;
        Config cfg;
        std::filesystem::path pathToMvcmd;
        bool hasPipeline;
    };
    void monitorCallback(std::chrono::milliseconds watchdogTimeout, const PrevInfo& prev);
    void collectAndLogCrashDump(DeviceBase* device = nullptr);
    void waitForRebootAndCollectCrashDump();
    void waitForGateAndCollectCrashDump();
    CrashDumpRVC2::CrashReportCollection getCrashReportCollectionRVC2(bool clear = true);
    mutable std::mutex deviceInfoMtx;  // Guards deviceInfo: written by the constructor and the monitor thread, read by any thread
    DeviceInfo deviceInfo;
    std::optional<Version> bootloaderVersion;

    int uniqueCallbackId = 0;
    std::mutex logCallbackMapMtx;
    std::unordered_map<int, std::function<void(LogMessage)>> logCallbackMap;

    std::mutex crashdumpCallbackMtx;
    std::function<void(std::shared_ptr<CrashDump>)> crashdumpCallback;

    std::thread watchdogThread;
    std::atomic<bool> watchdogRunning{true};
    std::atomic<bool> crashed{false};
    std::condition_variable watchdogCondVar;
    std::mutex watchdogMtx;

    std::thread timesyncThread;
    std::atomic<bool> timesyncRunning{true};

    std::thread loggingThread;
    std::atomic<bool> loggingRunning{true};

    std::thread profilingThread;
    std::atomic<bool> profilingRunning{true};

    std::thread monitorThread;
    std::mutex lastWatchdogPingTimeMtx;
    std::chrono::steady_clock::time_point lastWatchdogPingTime;

    std::unique_ptr<XLinkStream> rpcStream;

    std::unique_ptr<DeviceGate> gate;

    mutable std::mutex closedMtx;
    bool closed{false};

    class Impl;
    Pimpl<Impl> pimpl;

    Config config;

    std::filesystem::path firmwarePath;
    bool dumpOnly = false;

    std::thread telemetryEventThread;
    std::atomic<bool> telemetryEventRunning{false};
    std::mutex telemetryEventStreamMtx;
    std::shared_ptr<XLinkStream> telemetryEventStream;
    std::string tmpDeviceId;
    std::chrono::steady_clock::time_point telemetryCreatedAt;
    bool telemetryLifecycleStarted = false;

    std::optional<PipelineSchema> pipelineSchema;

    int maxReconnectionAttempts = 1;
    std::weak_ptr<PipelineImpl> pipelinePtr;
    void setActiveTelemetryPipeline(std::string telemetryPipelineId, nlohmann::json imuNode);
    std::atomic<DeviceState> pipelineDeviceState{DeviceState::RUNNING};
    std::atomic<bool> crashDumpHandled{false};
    std::atomic<bool> isClosing{false};  // if true, don't attempt to reconnect
    std::function<void(ReconnectionStatus)> reconnectionCallback = nullptr;

    void notifyPipelineDeviceState(DeviceState state);

    void mockCameraFeatures(const std::filesystem::path& replayPath);
    bool hasMockedFeatures = false;
};
}  // namespace dai
