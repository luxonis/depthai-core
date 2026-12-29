#pragma once

#include <chrono>
#include <optional>
#include <unordered_map>
#include <vector>

#include "depthai/common/optional.hpp"
#include "depthai/config/config.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/utility/ProtoSerializable.hpp"

namespace dai {

struct IMUReport {
    enum class Accuracy : std::uint8_t {
        UNRELIABLE = 0,
        LOW = 1,
        MEDIUM = 2,
        HIGH = 3,
    };
    /**
     * The sequence number increments once for each report sent.  Gaps
     * in the sequence numbers indicate missing or dropped reports.
     * Max value 2^32 after which resets to 0.
     */
    int32_t sequence = 0;

    /** Accuracy of sensor */
    Accuracy accuracy = Accuracy::UNRELIABLE;

    /** Generation timestamp, synced to host time */
    Timestamp timestamp = {};

    /** Generation timestamp, direct device monotonic clock */
    Timestamp tsDevice = {};

    /** Generation timestamp, direct device system clock */
    std::optional<Timestamp> tsSystem;

    /**
     * Retrieves timestamp related to dai::Clock::now()
     */
    std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> getTimestamp() const {
        return timestamp.get<std::chrono::steady_clock>();
    }

    /**
     * Retrieves timestamp directly captured from device's monotonic clock,
     * not synchronized to host time. Used mostly for debugging
     */
    std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration> getTimestampDevice() const {
        return tsDevice.get<std::chrono::steady_clock>();
    }

    /**
     * Retrieves timestamp directly captured from device's system clock,
     * can be synchronized with PTP
     */
    std::optional<std::chrono::time_point<std::chrono::system_clock, std::chrono::system_clock::duration>> getTimestampSystem() const {
        if(!tsSystem.has_value()) {
            return std::nullopt;
        }
        return tsSystem->get<std::chrono::system_clock>();
    }

    /**
     * Retrieves IMU report sequence number
     */
    int32_t getSequenceNum() const {
        return sequence;
    }
};
DEPTHAI_SERIALIZE_EXT_DECL(IMUReport, sequence, accuracy, timestamp, tsDevice, tsSystem);

/**
 * @brief Accelerometer
 *
 * Units are [m/s^2]
 */
struct IMUReportAccelerometer : public IMUReport {
    float x = 0;
    float y = 0;
    float z = 0;
};
DEPTHAI_SERIALIZE_EXT_DECL(IMUReportAccelerometer, x, y, z, sequence, accuracy, timestamp, tsDevice, tsSystem);

/**
 * @brief Gyroscope
 *
 * Units are [rad/s]
 */
struct IMUReportGyroscope : public IMUReport {
    float x = 0;
    float y = 0;
    float z = 0;
};
DEPTHAI_SERIALIZE_EXT_DECL(IMUReportGyroscope, x, y, z, sequence, accuracy, timestamp, tsDevice, tsSystem);

/**
 * @brief Magnetic field
 *
 * Units are [uTesla]
 */
struct IMUReportMagneticField : public IMUReport {
    float x = 0;
    float y = 0;
    float z = 0;
};
DEPTHAI_SERIALIZE_EXT_DECL(IMUReportMagneticField, x, y, z, sequence, accuracy, timestamp, tsDevice, tsSystem);

/**
 * @brief Rotation Vector with Accuracy
 *
 * Contains quaternion components: i,j,k,real
 */
struct IMUReportRotationVectorWAcc : public IMUReport {
    float i = 0;                      /**< @brief Quaternion component i */
    float j = 0;                      /**< @brief Quaternion component j */
    float k = 0;                      /**< @brief Quaternion component k */
    float real = 0;                   /**< @brief Quaternion component, real */
    float rotationVectorAccuracy = 0; /**< @brief Accuracy estimate [radians], 0 means no estimate */
};
DEPTHAI_SERIALIZE_EXT_DECL(IMUReportRotationVectorWAcc, i, j, k, real, rotationVectorAccuracy, sequence, accuracy, timestamp, tsDevice, tsSystem);

/**
 * IMU output
 *
 * Contains combined output for all possible modes. Only the enabled outputs are populated.
 */
struct IMUPacket {
    IMUReportAccelerometer acceleroMeter;
    IMUReportGyroscope gyroscope;
    IMUReportMagneticField magneticField;
    IMUReportRotationVectorWAcc rotationVector;
};

DEPTHAI_SERIALIZE_EXT_DECL(IMUPacket, acceleroMeter, gyroscope, magneticField, rotationVector);

/**
 * IMUData message. Carries normalized detection results
 */
class IMUData : public Buffer, public ProtoSerializable {
   public:
    IMUData() = default;
    virtual ~IMUData();

    /// Detections
    std::vector<IMUPacket> packets;
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::IMUData;
    }

#ifdef DEPTHAI_ENABLE_PROTOBUF
    /**
     * Serialize message to proto buffer
     *
     * @returns serialized message
     */
    std::vector<std::uint8_t> serializeProto(bool = false) const override;

    /**
     * @brief Set from a deserialized protobuf message of this object
     */
    void deserializeProto(const std::vector<std::uint8_t>& bytes) override;

    /**
     * Serialize schema to proto buffer
     *
     * @returns serialized schema
     */
    ProtoSerializable::SchemaPair serializeSchema() const override;
#endif

    DEPTHAI_SERIALIZE_DECL(IMUData, Buffer::ts, Buffer::tsDevice, Buffer::tsSystem, Buffer::sequenceNum, packets);
};

}  // namespace dai
