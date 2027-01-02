// IWYU pragma: private, include "depthai/depthai.hpp"
#pragma once

#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include "AssetManager.hpp"
#include "DeviceNode.hpp"
#include "Node.hpp"
#include "PipelineStateApi.hpp"
#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/WorldConstraints.hpp"
#include "depthai/device/BoardConfig.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/device/Device.hpp"
#include "depthai/openvino/OpenVINO.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/PipelineSchema.hpp"
#include "depthai/pipeline/datatype/PipelineState.hpp"
#include "depthai/pipeline/node/Camera.hpp"
#include "depthai/properties/GlobalProperties.hpp"
#include "depthai/utility/RecordReplay.hpp"

namespace dai {

namespace fs = std::filesystem;

enum class PipelineAutoCalibrationMode : int {
    OFF = 0,
    ON_START = 1,
    CONTINUOUS = 2,
};

class PipelineImpl;

/**
 * @brief Represents the pipeline, set of nodes and connections between them
 */
class Pipeline {
    friend class PipelineImpl;
    friend class Device;

    struct Owner;

    std::shared_ptr<PipelineImpl> pimpl;
    std::shared_ptr<void> owner;

    template <typename N>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && !std::is_base_of<HostRunnable, N>::value, std::shared_ptr<N>> createNode() {
        auto device = getDefaultDevice();
        if(device == nullptr) {
            throw std::runtime_error("Pipeline is host only, cannot create device node");
        }
        return N::create(device);
    }

    template <typename N, typename... Rest>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && !std::is_base_of<HostRunnable, N>::value, std::shared_ptr<N>> createNode(
        std::shared_ptr<Device> device, Rest&&... rest) {
        if(device == nullptr) {
            throw std::runtime_error("Explicit device is null");
        }
        return N::create(device, std::forward<Rest>(rest)...);
    }

    template <typename N, typename First, typename... Rest>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && !std::is_base_of<HostRunnable, N>::value
                         && !std::is_same_v<std::decay_t<First>, std::shared_ptr<Device>>,
                     std::shared_ptr<N>>
    createNode(First&& first, Rest&&... rest) {
        auto device = getDefaultDevice();
        if(device == nullptr) {
            throw std::runtime_error("Pipeline is host only, cannot create device node");
        }
        return N::create(device, std::forward<First>(first), std::forward<Rest>(rest)...);
    }

    template <typename N>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && std::is_base_of<HostRunnable, N>::value, std::shared_ptr<N>> createNode() {
        auto device = getDefaultDevice();
        if(device == nullptr) {
            return N::create();
        }
        return N::create(device);
    }

    template <typename N, typename... Rest>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && std::is_base_of<HostRunnable, N>::value, std::shared_ptr<N>> createNode(
        std::shared_ptr<Device> device, Rest&&... rest) {
        if(device == nullptr) {
            throw std::runtime_error("Explicit device is null");
        }
        return N::create(device, std::forward<Rest>(rest)...);
    }

    template <typename N, typename First, typename... Rest>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value && std::is_base_of<HostRunnable, N>::value
                         && !std::is_same_v<std::decay_t<First>, std::shared_ptr<Device>>,
                     std::shared_ptr<N>>
    createNode(First&& first, Rest&&... rest) {
        auto device = getDefaultDevice();
        if(device == nullptr) {
            return N::create(std::forward<First>(first), std::forward<Rest>(rest)...);
        }
        return N::create(device, std::forward<First>(first), std::forward<Rest>(rest)...);
    }

    template <typename N, typename... Args>
    std::enable_if_t<!std::is_base_of<DeviceNode, N>::value, std::shared_ptr<N>> createNode(Args&&... args) {
        return N::create(std::forward<Args>(args)...);
    }

   public:
    using AutoCalibrationMode = PipelineAutoCalibrationMode;
    using NodeConnectionMap = Node::PipelineConnectionMap;

    PipelineImpl* impl() {
        return pimpl.get();
    }
    const PipelineImpl* impl() const {
        return pimpl.get();
    }

    Pipeline(const Pipeline&) = default;
    Pipeline& operator=(const Pipeline&) = default;
    Pipeline(Pipeline&& other) noexcept : Pipeline(static_cast<const Pipeline&>(other)) {}
    Pipeline& operator=(Pipeline&& other) noexcept {
        return operator=(static_cast<const Pipeline&>(other));
    }
    ~Pipeline() = default;

    std::vector<std::shared_ptr<Node>> getSourceNodes();

    /**
     * Creates a pipeline
     * @param createImplicitDevice If true, creates a default device (default = true)
     */
    explicit Pipeline(bool createImplicitDevice = true);

    /**
     * Creates a pipeline with specified device
     */
    explicit Pipeline(std::shared_ptr<Device> device);

    /**
     * Creates a non-owning pipeline handle wrapping an existing implementation
     */
    explicit Pipeline(std::shared_ptr<PipelineImpl> pimpl);

    /**
     * @returns Global properties of current pipeline
     */
    GlobalProperties getGlobalProperties() const;

    /**
     * Sets global properties of pipeline
     */
    void setGlobalProperties(GlobalProperties globalProperties);

    /**
     * Apply the distortion refinements of the calibration (see CalibrationHandler::setDistortionRefinement) when
     * StereoDepth and Rectification rectify images, and when Camera (enableUndistortion) and ImageManip undistort them. Off by
     * default. Raw images stay raw, and a camera without a refinement keeps using its OpenCV model. While on, the pipeline
     * refuses to start when a refinement is invalid, or when the calibration has refinements and StereoDepth has a custom mesh
     * or homography rectification. Align depth to an undistorted image, as without refinements.
     * ImgTransformation and the nodes that read raw images, like VIO and ToF, use the OpenCV model alone.
     * DynamicCalibration and AutoCalibration estimate the camera poses with the refinements, and keep them.
     */
    void enableDistortionRefinement(bool enable = true);

    /**
     * Whether the pipeline applies distortion refinements, see enableDistortionRefinement
     */
    bool isDistortionRefinementEnabled() const;

    /**
     * Sets default device properties
     */
    void setDefaultDeviceProperties(DeviceProperties deviceProperties);

    /**
     * Sets default device properties reference. The properties should live at least as long as the pipeline.
     */
    void setDefaultDevicePropertiesRef(DeviceProperties* deviceProperties);

    /**
     * Gets a copy of default device properties. If pipeline is in host only mode, returns host properties, otherwise returns device properties
     */
    std::optional<DeviceProperties> getDefaultDeviceProperties() const;

    /**
     * @returns Pipeline schema
     */
    PipelineSchema getPipelineSchema(SerializationType type = DEFAULT_SERIALIZATION_TYPE, bool includePipelineDebugging = true) const;

    /**
     * @returns Device pipeline schema (without host only nodes and connections)
     */
    PipelineSchema getDevicePipelineSchema(SerializationType type = DEFAULT_SERIALIZATION_TYPE, bool includePipelineDebugging = true) const;

    void serialize(PipelineSchema& schema, Assets& assets, std::vector<std::uint8_t>& assetStorage) const;

    /// Returns whole pipeline represented as JSON
    nlohmann::json serializeToJson(bool includeAssests = true) const;

    /**
     * Creates and adds a node to the pipeline.
     *
     * Node is specified by template argument N
     */
    template <class N, typename... Args>
    std::shared_ptr<N> create(Args&&... args) {
        static_assert(std::is_base_of<Node, N>::value, "Specified class is not a subclass of Node");
        auto node = createNode<N>(std::forward<Args>(args)...);
        add(node);
        return node;
    }

    /**
     * Creates a device node on the specified device and adds it to the pipeline.
     * The device becomes part of the pipeline on first use. Only device nodes can be
     * created this way - creating a host node with a device is a compile-time error.
     */
    template <class N, typename... Args>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value, std::shared_ptr<N>> create(std::shared_ptr<Device> device, Args&&... args) {
        static_assert(std::is_base_of<Node, N>::value, "Specified class is not a subclass of Node");
        if(device == nullptr) {
            throw std::runtime_error("Explicit device is null");
        }
        auto node = N::create(device, std::forward<Args>(args)...);
        add(node);
        return node;
    }

    /**
     * Creates a device node on the specified device and adds it to the pipeline.
     * Same as create(device, ...) - kept as an explicitly named alternative.
     */
    template <class N, typename... Args>
    std::enable_if_t<std::is_base_of<DeviceNode, N>::value, std::shared_ptr<N>> createForDevice(std::shared_ptr<Device> device, Args&&... args) {
        return create<N>(std::move(device), std::forward<Args>(args)...);
    }

    /**
     * Adds an existing node to the pipeline
     */
    void add(std::shared_ptr<Node> node);

    /// Removes a node from pipeline
    void remove(std::shared_ptr<Node> node);

    /// Get a vector of all nodes
    std::vector<std::shared_ptr<Node>> getAllNodes() const;

    /// Get node with id if it exists, nullptr otherwise
    std::shared_ptr<const Node> getNode(Node::Id id) const;
    /// Get node with id if it exists, nullptr otherwise
    std::shared_ptr<Node> getNode(Node::Id id);

    /// Get all connections
    std::vector<Node::Connection> getConnections() const;

    /// Get pipelines AssetManager as reference
    const AssetManager& getAssetManager() const;

    /// Get pipelines AssetManager as reference
    AssetManager& getAssetManager();

    /// Set a specific OpenVINO version to use with this pipeline
    void setOpenVINOVersion(OpenVINO::Version version);

    /**
     * Sets the calibration in pipeline which overrides the calibration data in eeprom
     *
     * @param calibrationDataHandler CalibrationHandler object which is loaded with calibration information.
     */
    void setCalibrationData(CalibrationHandler calibrationDataHandler);

    /**
     * gets the calibration data which is set through pipeline
     *
     * @return the calibrationHandler with calib data in the pipeline
     */
    CalibrationHandler getCalibrationData() const;

    /**
     * check if calib data is available on the device
     * @return true - calib data is available
     * @return false - calib data is not available
     */
    bool isCalibrationDataAvailable() const;

    /**
     * gets the eeprom data from the pipeline
     *
     * @return eepromData from the the pipeline
     */
    std::optional<EepromData> getEepromData() const;

    /**
     * Sets the eeprom data in pipeline
     *
     * @param eepromData EepromData object that is loaded in the pipeline.
     */
    void setEepromData(std::optional<EepromData> eepromData);

    /**
     * Sets the cross-device calibration graph shared by all devices in the pipeline.
     *
     * The graph is validated with beta::MultiDeviceCalibrationHandler. Before the
     * pipeline is built it is only stored and travels to the devices with the
     * pipeline schema. On a built pipeline it is additionally checked against every
     * assigned device's local calibration and pushed to all assigned devices at
     * runtime, so already streaming Camera and ToF nodes switch to the new graph.
     *
     * @throws std::invalid_argument when the graph structure is invalid
     * @throws std::runtime_error when a device's local calibration does not match
     * the graph or a device rejects the update; devices updated before the failure
     * are restored to the previous graph and the pipeline keeps the previous graph
     * @param graph Directed cross-device calibration edges.
     */
    void setMultiDeviceCalibration(std::vector<MultiDeviceExtrinsics> graph);

    /**
     * Gets the cross-device calibration graph from the pipeline
     *
     * @return the graph when one is set, std::nullopt otherwise
     */
    std::optional<std::vector<MultiDeviceExtrinsics>> getMultiDeviceCalibration() const;

    /**
     * Removes any cross-device calibration graph from the pipeline.
     *
     * On a built pipeline the removal is pushed to all assigned devices, which then
     * publish their local calibration metadata again.
     *
     * @throws std::runtime_error when a device rejects the update
     */
    void clearMultiDeviceCalibration();

    /**
     * Gets the eeprom id from the pipeline
     *
     * @return eeprom id from the pipeline
     */
    uint32_t getEepromId() const;

    /// Set a camera IQ (Image Quality) tuning blob, used for all cameras
    void setCameraTuningBlobPath(const fs::path& path);

    /// Set a camera IQ (Image Quality) tuning blob, used for specific board socket
    void setCameraTuningBlobPath(CameraBoardSocket socket, const fs::path& path);

    /**
     * Set chunk size for splitting device-sent XLink packets, in bytes. A larger value could
     * increase performance, with 0 disabling chunking. A negative value won't modify the
     * device defaults - configured per protocol, currently 64*1024 for both USB and Ethernet.
     */
    void setXLinkChunkSize(int sizeBytes);

    /**
     * SIPP (Signal Image Processing Pipeline) internal memory pool.
     * SIPP is a framework used to schedule HW filters, e.g. ISP, Warp, Median filter etc.
     * Changing the size of this pool is meant for advanced use cases, pushing the limits of the HW.
     * By default memory is allocated in high speed CMX memory. Setting to 0 will allocate in DDR 256 kilobytes.
     * Units are bytes.
     */
    void setSippBufferSize(int sizeBytes);

    /**
     * SIPP (Signal Image Processing Pipeline) internal DMA memory pool.
     * SIPP is a framework used to schedule HW filters, e.g. ISP, Warp, Median filter etc.
     * Changing the size of this pool is meant for advanced use cases, pushing the limits of the HW.
     * Memory is allocated in high speed CMX memory
     * Units are bytes.
     */
    void setSippDmaBufferSize(int sizeBytes);

    /// Sets board configuration
    void setBoardConfig(BoardConfig board);

    /// Sets implicit automatic calibration policy for this pipeline.
    void setAutoCalibrationMode(AutoCalibrationMode mode);

    /// Gets implicit automatic calibration policy for this pipeline.
    AutoCalibrationMode getAutoCalibrationMode() const;

    /**
     * Gives the implicit AutoCalibration node (see setAutoCalibrationMode()) a metric reference through markers in
     * the scene, see node::DynamicCalibration::setWorldConstraints(). Has no effect on nodes the user creates; set
     * before the pipeline is built.
     */
    void setAutoCalibrationWorldConstraints(const WorldConstraints& constraints);
    /// Same as setAutoCalibrationWorldConstraints() with the JSON form described in WorldConstraints.
    void setAutoCalibrationWorldConstraintsFromJson(const std::string& json);
    /// Same as setAutoCalibrationWorldConstraints() with the JSON form read from a file.
    void setAutoCalibrationWorldConstraintsFromFile(const std::filesystem::path& path);
    /// Remove the marker constraints of the implicit AutoCalibration node again. Takes effect before the pipeline is built.
    void clearAutoCalibrationWorldConstraints();
    /// The marker constraints set with setAutoCalibrationWorldConstraints(), or none.
    std::optional<WorldConstraints> getAutoCalibrationWorldConstraints() const;

    /// Gets board configuration
    BoardConfig getBoardConfig() const;

    /// Get device configuration needed for this pipeline
    Device::Config getDeviceConfig() const;

    bool isRunning() const;

    bool isBuilt() const;

    void build();
    void buildDevice();
    void start();
    void wait();
    /**
     * Stops the pipeline: signals host nodes to stop, waits for host node threads to return from run() (except
     * internal XLink bridge threads), and then closes the devices.
     *
     * A host node must leave run() once mainLoop() or its isRunning() returns false, or stop() does not return.
     * Any worker thread that a host node starts and joins must check the node's isRunning() (Pipeline::isRunning()
     * stays true on non-node threads until the devices close) and call Node::stopPipeline() rather than
     * Pipeline::stop() to request a stop.
     *
     * Called from a host node thread, a queue callback, a device state or device log callback, or inside start() or
     * stop() of any pipeline (for example from onStart() or onStop()), stop() signals teardown asynchronously and
     * returns at once. When the last owning Pipeline is destroyed on a host node thread of this pipeline or in one of
     * these places, the destructor also only starts the stop. Call wait() from an external thread to wait for all host
     * node threads, including XLink bridges and any asynchronous stop, to finish.
     */
    void stop();
    void processTasks(bool waitForTasks = false, double timeoutSeconds = -1.0);
    void run();

    std::shared_ptr<Device> getDefaultDevice();
    std::shared_ptr<const Device> getDefaultDevice() const;

    /**
     * Add a device to the pipeline. The first device added to a pipeline created
     * without an implicit device is promoted to the default device (master), so
     * nodes created without an explicit device run on it.
     *
     * @param device Already constructed device to add
     * @returns The added device
     */
    std::shared_ptr<Device> addDevice(std::shared_ptr<Device> device);

    /**
     * Construct a device from the given device info and add it to the pipeline.
     *
     * @param deviceInfo Device info to construct the device from
     * @returns The constructed device
     */
    std::shared_ptr<Device> addDevice(const DeviceInfo& deviceInfo);

    /**
     * Construct a device from a device id, IP address or name and add it to the pipeline.
     *
     * @param idOrIpOrName Device id, IP address or name to construct the device from
     * @returns The constructed device
     */
    std::shared_ptr<Device> addDevice(const std::string& idOrIpOrName);

    /**
     * Get all devices that are part of this pipeline - the default device (master)
     * first, then the rest in registration order. Devices become part of the pipeline
     * explicitly via addDevice or implicitly on first use by a node.
     */
    std::vector<std::shared_ptr<Device>> getDevices() const;

    /**
     * Get the pipeline-level state of a device: RUNNING, DISCONNECTED, RECONNECTING
     * or FAILED. Losing a device does not stop the pipeline (its streams go idle)
     * unless it was the last device alive or a device consuming other devices' streams.
     * See setStopOnDeviceLoss to stop on any device loss.
     */
    DeviceState getDeviceState(const std::shared_ptr<Device>& device) const;

    /**
     * Set a callback invoked on every device state transition. The callback is invoked
     * from the affected device's monitor thread; do not block in it and do not call
     * pipeline stop/start from it directly.
     */
    void setDeviceStateCallback(std::function<void(std::shared_ptr<Device>, DeviceState)> callback);

    /**
     * Stop the pipeline when any device that runs a node is lost for good (strict mode).
     * Off by default (permissive mode): the pipeline keeps running, the lost device's
     * streams go idle and it stops only when the last device alive or a device consuming
     * other devices' streams is lost.
     *
     * A device is lost for good when its state becomes FAILED - after the reconnection
     * attempts are exhausted. To stop as soon as a device disconnects, disable reconnection
     * on the devices (Device::setMaxReconnectionAttempts(0)). Can be changed while the
     * pipeline runs.
     *
     * @param stop True to stop the pipeline on any device loss
     */
    void setStopOnDeviceLoss(bool stop);

    /// Get whether the pipeline stops when any device that runs a node is lost for good
    bool getStopOnDeviceLoss() const;

    /// Set a camera IQ (Image Quality) tuning blob for all cameras of the given pipeline device
    void setCameraTuningBlobPath(const std::shared_ptr<Device>& device, const fs::path& path);

    /// Set a camera IQ (Image Quality) tuning blob for a specific board socket of the given pipeline device
    void setCameraTuningBlobPath(const std::shared_ptr<Device>& device, CameraBoardSocket socket, const fs::path& path);

    /// Set chunk size for splitting device-sent XLink packets for the given pipeline device; see the no-device overload
    void setXLinkChunkSize(const std::shared_ptr<Device>& device, int sizeBytes);

    /// Set the SIPP buffer size of the given pipeline device; see the no-device overload
    void setSippBufferSize(const std::shared_ptr<Device>& device, int sizeBytes);

    /// Set the SIPP DMA buffer size of the given pipeline device; see the no-device overload
    void setSippDmaBufferSize(const std::shared_ptr<Device>& device, int sizeBytes);

    /**
     * Sets the board configuration for the given pipeline device. Board configuration
     * is applied when a device boots, so for an already connected device it only takes
     * effect on flows that (re)boot with this pipeline's configuration.
     */
    void setBoardConfig(const std::shared_ptr<Device>& device, const BoardConfig& board);

    /// Gets the board configuration of the given pipeline device
    BoardConfig getBoardConfig(const std::shared_ptr<Device>& device) const;

    /// Get device configuration needed for this pipeline, for the given pipeline device
    Device::Config getDeviceConfig(const std::shared_ptr<Device>& device) const;

    /// Sets the calibration of the given pipeline device, overriding the one in eeprom
    void setCalibrationData(const std::shared_ptr<Device>& device, const CalibrationHandler& calibrationDataHandler);

    /// Check if calibration data is available on the given pipeline device
    bool isCalibrationDataAvailable(const std::shared_ptr<Device>& device) const;

    /// Gets the calibration data of the given pipeline device
    CalibrationHandler getCalibrationData(const std::shared_ptr<Device>& device) const;

    /// Sets the eeprom data of the given pipeline device
    void setEepromData(const std::shared_ptr<Device>& device, const std::optional<EepromData>& eepromData);

    /// Gets the eeprom data of the given pipeline device
    std::optional<EepromData> getEepromData(const std::shared_ptr<Device>& device) const;

    /// Gets the eeprom id of the given pipeline device
    uint32_t getEepromId(const std::shared_ptr<Device>& device) const;

    /// Sets device properties of the given pipeline device
    void setDeviceProperties(const std::shared_ptr<Device>& device, const DeviceProperties& deviceProperties);

    /// Gets device properties of the given pipeline device
    DeviceProperties getDeviceProperties(const std::shared_ptr<Device>& device) const;

    std::string getTelemetryPipelineId() const;

    void addTask(std::function<void()> task);

    /// Record and Replay
    void enableHolisticRecord(const RecordConfig& config);
    /**
     * Replay a holistic recording.
     * @param pathToRecording Archive or directory produced by holistic record.
     * @param onEnd How playback ends. Omitted uses replayOnEnd in the recording's record_config.json, or loop when that field is absent.
     * LOOP plays again. STOP plays once and stops the pipeline after every stream has finished. NOTHING plays once and leaves the pipeline running.
     * This argument overrides the JSON field. DEPTHAI_REPLAY_ON_END=loop, stop, or nothing overrides that field only when replay is enabled with
     * DEPTHAI_REPLAY.
     */
    void enableHolisticReplay(const std::string& pathToRecording, std::optional<HolisticReplayOnEnd> onEnd = std::nullopt);
    bool isHolisticRecordEnabled() const;
    bool isHolisticReplayEnabled() const;

    /// Pipeline debugging
    void enablePipelineDebugging(bool enable = true);
    bool isPipelineDebuggingEnabled() const;

    std::shared_ptr<MessageQueue> getPipelineStateOut() const;
    std::shared_ptr<InputQueue> getPipelineStateRequest() const;

    PipelineStateApi getPipelineState();
};

}  // namespace dai
