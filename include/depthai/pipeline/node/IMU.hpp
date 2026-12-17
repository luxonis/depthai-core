#pragma once

#include <depthai/pipeline/DeviceNode.hpp>
#include <depthai/properties/IMUProperties.hpp>

namespace dai {
namespace node {

/**
 * @brief IMU node for BNO08X.
 */
class IMU : public DeviceNodeCRTP<DeviceNode, IMU, IMUProperties>, public SourceNode {
   protected:
    bool isSourceNode() const override;
    NodeRecordParams getNodeRecordParams() const override;
    Output& getRecordOutput() override;
    Input& getReplayInput() override;

   public:
    constexpr static const char* NAME = "IMU";
    using DeviceNodeCRTP::DeviceNodeCRTP;

    /**
     * Outputs IMUData message that carries IMU packets.
     *
     * Each packet has the newest sample of each enabled report, and each report keeps its own rate. A report without a
     * new sample since the previous packet has its last sample again, with the same sequence number and timestamps:
     * compare its device timestamp with the one in the previous packet to find its new samples. There is one packet for each
     * sample of the fastest report, and one more when another report delivers two samples between two of them.
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::IMUData, false}}}}};

    /**
     * Mock IMU data for replaying recorded data
     */
    Input mockIn{*this, {"mockIn", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::IMUData, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};

    /**
     * Enable a new IMU sensor with explicit configuration
     * @throws std::invalid_argument when the report rate is 0 Hz
     */
    void enableIMUSensor(IMUSensorConfig sensorConfig);

    /**
     * Enable a list of IMU sensors with explicit configuration
     * @throws std::invalid_argument when a report rate is 0 Hz
     */
    void enableIMUSensor(const std::vector<IMUSensorConfig>& sensorConfigs);

    /**
     * Enable a new IMU sensor with default configuration
     * @param reportRate Requested rate in Hz; the sensor rounds it to a rate it supports and each report is delivered at its own rate
     * @throws std::invalid_argument when reportRate is 0
     */
    void enableIMUSensor(IMUSensor sensor, uint32_t reportRate);

    /**
     * Enable a list of IMU sensors with default configuration
     * @param reportRate Requested rate in Hz of each sensor; the sensor rounds it to a rate it supports
     * @throws std::invalid_argument when reportRate is 0
     */
    void enableIMUSensor(const std::vector<IMUSensor>& sensors, uint32_t reportRate);

    /**
     * Above this packet threshold data will be sent to host, if queue is not blocked
     */
    void setBatchReportThreshold(std::int32_t batchReportThreshold);

    /**
     * Above this packet threshold data will be sent to host, if queue is not blocked
     */
    std::int32_t getBatchReportThreshold() const;

    /**
     * Maximum number of IMU packets in a batch report
     */
    void setMaxBatchReports(std::int32_t maxBatchReports);

    /**
     * Maximum number of IMU packets in a batch report
     */
    std::int32_t getMaxBatchReports() const;

    /**
     * Whether to perform firmware update or not.
     * Default value: false.
     */
    void enableFirmwareUpdate(bool enable);
};

}  // namespace node
}  // namespace dai
