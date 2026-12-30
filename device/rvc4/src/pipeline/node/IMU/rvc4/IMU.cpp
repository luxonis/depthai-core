#include "IMU.hpp"

#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <memory>
#include <optional>
#include <stdexcept>
#include <unordered_set>

#include "depthai/common/Timestamp.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "depthai/utility/JoiningThread.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utilities/ClockOffset.hpp"
#include "utilities/MatrixUtils.hpp"

#include <hardware/sensors.h>

#include "utilities/IMUDiscovery.hpp"

namespace dai {
namespace gate {

static_assert(sizeof(sensors_event_t) == 104, "sensors_event_t layout differs from the sensor hub record layout");
static_assert(offsetof(sensors_event_t, timestamp) == 16 && offsetof(sensors_event_t, flags) == 88,
              "sensors_event_t layout differs from the sensor hub record layout");

static std::string DEFAULT_IMU_FW_VERSION = "0.45.0";

std::unordered_set<int> IMU::reportIdsRequested;
spdlog::logger* IMU::pLogger = nullptr;

std::string IMU::firmwareVersion = DEFAULT_IMU_FW_VERSION;
std::string IMU::latestAvailableFirmwareVersion = DEFAULT_IMU_FW_VERSION;
std::string IMU::detectedImu = "NONE";
bool IMU::probed = false;
std::mutex IMU::imuMtx;
std::atomic<bool> IMU::instanceCount{0};

bool readerStopped = false;
std::condition_variable cv;
enum ReportSlot : size_t { ACCELEROMETER, GYROSCOPE, MAGNETOMETER, ROTATION_VECTOR, REPORT_SLOTS };
constexpr size_t MAX_PENDING_SAMPLES = 256;
struct PendingSample {
    std::chrono::steady_clock::time_point time;
    dai::IMUPacket packet;
};
struct PendingSamples {  // File-scope state below is safe only with the single instance that IMU::instanceCount enforces in run()
    std::deque<PendingSample> samples;
    std::chrono::steady_clock::time_point last, lastTaken;
    std::chrono::steady_clock::duration period{};
};
static std::array<PendingSamples, REPORT_SLOTS> pendingSamples;
static dai::ImuCalibrationParams imuCalibrationParams = {};
static std::vector<std::vector<float>> imuRotationMatrix = dai::kIdentityRotationMatrix;
static bool rotateAccelerometerUncalibrated = false;
static bool rotateGyroscopeUncalibrated = false;
static bool rotateMagnetometerUncalibrated = false;
static bool applyAccelerometerCalibration = false;
static bool applyGyroscopeCalibration = false;

static std::optional<ReportSlot> reportSlot(uint32_t sensorType) {
    switch(sensorType) {
        case SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED:
            return ACCELEROMETER;
        case SENSOR_TYPE_GYROSCOPE_UNCALIBRATED:
            return GYROSCOPE;
        case SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED:
            return MAGNETOMETER;
        case SENSOR_TYPE_ROTATION_VECTOR:
            return ROTATION_VECTOR;
        default:
            return std::nullopt;
    }
}

static void pushSample(size_t slot, std::chrono::steady_clock::time_point time, const dai::IMUPacket& packet) {
    auto& pending = pendingSamples[slot];
    if(pending.last != std::chrono::steady_clock::time_point{}) {
        const auto step = time - pending.last;
        pending.period = pending.period == std::chrono::steady_clock::duration::zero() ? step : pending.period + (step - pending.period) / 16;
    }
    pending.last = time;
    if(pending.samples.size() == MAX_PENDING_SAMPLES) {
        pending.samples.pop_front();
    }
    pending.samples.push_back({time, packet});
}

static bool takeSlowestWithNearestSamples(const std::array<bool, REPORT_SLOTS>& enabled, dai::IMUPacket& packet) {
    std::optional<size_t> slowest;
    for(size_t slot = 0; slot < REPORT_SLOTS; ++slot) {
        if(!enabled[slot]) continue;
        if(pendingSamples[slot].samples.empty() || pendingSamples[slot].period == std::chrono::steady_clock::duration::zero()) return false;
        if(!slowest || pendingSamples[slot].period > pendingSamples[*slowest].period) slowest = slot;
    }
    if(!slowest) return false;
    auto& anchor = pendingSamples[*slowest].samples;
    while(!anchor.empty() && anchor.front().time <= pendingSamples[*slowest].lastTaken) anchor.pop_front();
    for(; !anchor.empty(); anchor.pop_front()) {
        const auto pairTime = anchor.front().time;
        bool partnersNear = true;
        for(size_t slot = 0; slot < REPORT_SLOTS; ++slot) {
            if(!enabled[slot] || slot == *slowest) continue;
            auto& samples = pendingSamples[slot].samples;
            while(samples.size() > 1 && abs(samples[1].time - pairTime) <= abs(samples[0].time - pairTime)) samples.pop_front();
            const auto distance = samples.front().time - pairTime;
            if(samples.size() == 1 && -2 * distance > pendingSamples[slot].period) return false;
            partnersNear = partnersNear && abs(distance) <= pendingSamples[slot].period;
        }
        if(!partnersNear) continue;
        const dai::IMUPacket none;
        const auto taken = [&](size_t slot) -> const dai::IMUPacket& { return enabled[slot] ? pendingSamples[slot].samples.front().packet : none; };
        packet.acceleroMeter = taken(ACCELEROMETER).acceleroMeter;
        packet.gyroscope = taken(GYROSCOPE).gyroscope;
        packet.magneticField = taken(MAGNETOMETER).magneticField;
        packet.rotationVector = taken(ROTATION_VECTOR).rotationVector;
        for(size_t slot = 0; slot < REPORT_SLOTS; ++slot) {
            if(enabled[slot]) pendingSamples[slot].lastTaken = pendingSamples[slot].samples.front().time;
        }
        anchor.pop_front();
        return true;
    }
    return false;
}

static void applyImuRotation(float& x, float& y, float& z) {
    if(!dai::is3x3Matrix(imuRotationMatrix) || dai::isZeroRotationMatrix(imuRotationMatrix)) {
        return;
    }

    dai::apply3x3Matrix(imuRotationMatrix, x, y, z);
}

static void applyImuRotationToQuaternion(float& x, float& y, float& z, float& w) {
    if(!dai::is3x3Matrix(imuRotationMatrix) || dai::isZeroRotationMatrix(imuRotationMatrix)) {
        return;
    }

    float rx = 0.0f;
    float ry = 0.0f;
    float rz = 0.0f;
    float rw = 1.0f;
    matrixToQuaternion(imuRotationMatrix, rx, ry, rz, rw);

    float tX = 0.0f;
    float tY = 0.0f;
    float tZ = 0.0f;
    float tW = 1.0f;
    quaternionMultiply(rx, ry, rz, rw, x, y, z, w, tX, tY, tZ, tW);

    float oX = 0.0f;
    float oY = 0.0f;
    float oZ = 0.0f;
    float oW = 1.0f;
    quaternionMultiply(tX, tY, tZ, tW, -rx, -ry, -rz, rw, oX, oY, oZ, oW);

    x = oX;
    y = oY;
    z = oZ;
    w = oW;
    normalizeQuaternion(x, y, z, w);
}

dai::Timestamp getTimestamp(uint64_t qtimerNs) {
    using namespace std::chrono;
    const auto steadyDuration = qtimerToSteady(nanoseconds(qtimerNs)).time_since_epoch();
    const auto secs = duration_cast<seconds>(steadyDuration);

    dai::Timestamp daiTimestamp;
    daiTimestamp.sec = secs.count();
    daiTimestamp.nsec = duration_cast<nanoseconds>(steadyDuration - secs).count();
    return daiTimestamp;
}

dai::Timestamp getTimestampSystem(uint64_t qtimerNs) {
    using namespace std::chrono;
    const auto systemDuration = qtimerToSystem(nanoseconds(qtimerNs)).time_since_epoch();
    const auto secs = duration_cast<seconds>(systemDuration);

    dai::Timestamp daiTimestamp;
    daiTimestamp.sec = secs.count();
    daiTimestamp.nsec = duration_cast<nanoseconds>(systemDuration - secs).count();
    return daiTimestamp;
}

static dai::Timestamp getHostTimestamp(dai::Timestamp deviceTimestamp) {
    using namespace std::chrono;
    const auto tpTimestamp = steadyToHost(deviceTimestamp.get());
    dai::Timestamp hostTimestamp;
    hostTimestamp.sec = duration_cast<seconds>(tpTimestamp.time_since_epoch()).count();
    hostTimestamp.nsec = duration_cast<nanoseconds>(tpTimestamp.time_since_epoch()).count() % 1000000000;
    return hostTimestamp;
}

static void setTimestampFromPackets(std::shared_ptr<dai::IMUData>& imuData) {
    dai::Timestamp deviceTs;
    dai::Timestamp hostTs;
    std::optional<dai::Timestamp> systemTs = std::nullopt;
    if(imuData->packets.empty()) {
        return;
    }
    for(const auto& packet : imuData->packets) {
        using namespace std::chrono;
        if(packet.acceleroMeter.tsDevice.get() > deviceTs.get()) {
            deviceTs = packet.acceleroMeter.tsDevice;
            hostTs = packet.acceleroMeter.timestamp;
        }
        if(packet.gyroscope.tsDevice.get() > deviceTs.get()) {
            deviceTs = packet.gyroscope.tsDevice;
            hostTs = packet.gyroscope.timestamp;
        }
        if(packet.magneticField.tsDevice.get() > deviceTs.get()) {
            deviceTs = packet.magneticField.tsDevice;
            hostTs = packet.magneticField.timestamp;
        }
        if(packet.rotationVector.tsDevice.get() > deviceTs.get()) {
            deviceTs = packet.rotationVector.tsDevice;
            hostTs = packet.rotationVector.timestamp;
        }

        if (packet.acceleroMeter.tsSystem.has_value()) {
            if (!systemTs.has_value()) {
                systemTs = packet.acceleroMeter.tsSystem;
            } else if (packet.acceleroMeter.tsSystem->get<system_clock>() > systemTs->get<system_clock>()) {
                systemTs = packet.acceleroMeter.tsSystem;
            }
        }
        if (packet.gyroscope.tsSystem.has_value()) {
            if (!systemTs.has_value()) {
                systemTs = packet.gyroscope.tsSystem;
            } else if (packet.gyroscope.tsSystem->get<system_clock>() > systemTs->get<system_clock>()) {
                systemTs = packet.gyroscope.tsSystem;
            }
        }
        if (packet.magneticField.tsSystem.has_value()) {
            if (!systemTs.has_value()) {
                systemTs = packet.magneticField.tsSystem;
            } else if (packet.magneticField.tsSystem->get<system_clock>() > systemTs->get<system_clock>()) {
                systemTs = packet.magneticField.tsSystem;
            }
        }
        if (packet.rotationVector.tsSystem.has_value()) {
            if (!systemTs.has_value()) {
                systemTs = packet.rotationVector.tsSystem;
            } else if (packet.rotationVector.tsSystem->get<system_clock>() > systemTs->get<system_clock>()) {
                systemTs = packet.rotationVector.tsSystem;
            }
        }

    }
    imuData->ts = hostTs;
    imuData->tsDevice = deviceTs;
    imuData->tsSystem = systemTs;
}
void IMU::readGenericDataProducer(char* shared_buff_ptr, size_t sharedBuffSize, uint32_t sampleRateHz) {
    if(nullptr == shared_buff_ptr) {
        return;
    }

    SensorEventReader reader(shared_buff_ptr, sharedBuffSize);
    SensorSample sample;
    dai::IMUPacket packet;

    while(isRunning()) {
        const SensorEventReader::Status status = reader.next(sample);

        if(status == SensorEventReader::Status::NO_EVENT) {
            usleep(1000000 / sampleRateHz);
            continue;
        }

        if(status == SensorEventReader::Status::SAMPLE) {
            {
                std::lock_guard<std::mutex> dataLock(imuMtx);
                packet.rotationVector.i = sample.data[0];
                packet.rotationVector.j = sample.data[1];
                packet.rotationVector.k = sample.data[2];
                packet.rotationVector.real = sample.data[3];
                applyImuRotationToQuaternion(
                    packet.rotationVector.i, packet.rotationVector.j, packet.rotationVector.k, packet.rotationVector.real);

                packet.rotationVector.rotationVectorAccuracy = 0;
                packet.rotationVector.accuracy = dai::IMUReport::Accuracy::HIGH;

                packet.rotationVector.tsDevice = getTimestamp(sample.timestamp);
                packet.rotationVector.timestamp = getHostTimestamp(packet.rotationVector.tsDevice);
                packet.rotationVector.tsSystem = getTimestampSystem(sample.timestamp);
                pushSample(ROTATION_VECTOR, packet.rotationVector.tsDevice.get(), packet);
            }
            cv.notify_one();
        }
    }

    {
        std::lock_guard<std::mutex> dataLock(imuMtx);
        readerStopped = true;
    }
    cv.notify_all();
}

void IMU::readMuxedDataProducer(char* shared_buff_ptr, size_t sharedBuffSize, uint32_t sampleRateHz) {
    if(nullptr == shared_buff_ptr) return;

    dai::IMUPacket packet;
    int previous_counter = 0;
    char* temp = shared_buff_ptr;
    char* end_ptr = shared_buff_ptr + sharedBuffSize;

    while(isRunning()) {
        sensors_event_t data = *reinterpret_cast<const sensors_event_t*>(temp);

        if(previous_counter >= data.reserved0) {
            usleep(1000000 / sampleRateHz);
            continue;
        }

        const auto slot = reportSlot(data.type);
        {
            std::lock_guard<std::mutex> dataLock(imuMtx);
            switch(data.type) {
                case SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED: {
                    packet.acceleroMeter.x = data.uncalibrated_accelerometer.uncalib[0];
                    packet.acceleroMeter.y = data.uncalibrated_accelerometer.uncalib[1];
                    packet.acceleroMeter.z = data.uncalibrated_accelerometer.uncalib[2];
                    if(rotateAccelerometerUncalibrated) {
                        applyImuRotation(packet.acceleroMeter.x, packet.acceleroMeter.y, packet.acceleroMeter.z);
                    }
                    if(applyAccelerometerCalibration) {
                        dai::apply3x4CalibrationMatrix(
                            imuCalibrationParams.accelerometer, packet.acceleroMeter.x, packet.acceleroMeter.y, packet.acceleroMeter.z);
                    }

                    packet.acceleroMeter.accuracy = dai::IMUReport::Accuracy::HIGH;
                    packet.acceleroMeter.tsDevice = getTimestamp(data.timestamp);
                    packet.acceleroMeter.timestamp = getHostTimestamp(packet.acceleroMeter.tsDevice);
                    packet.acceleroMeter.tsSystem = getTimestampSystem(data.timestamp);
                    packet.acceleroMeter.sequence = data.reserved0;

                    break;
                }
                case SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED:
                    packet.magneticField.x = data.uncalibrated_magnetic.uncalib[0];
                    packet.magneticField.y = data.uncalibrated_magnetic.uncalib[1];
                    packet.magneticField.z = data.uncalibrated_magnetic.uncalib[2];
                    if(rotateMagnetometerUncalibrated) {
                        applyImuRotation(packet.magneticField.x, packet.magneticField.y, packet.magneticField.z);
                    }

                    packet.magneticField.accuracy = dai::IMUReport::Accuracy::HIGH;
                    packet.magneticField.tsDevice = getTimestamp(data.timestamp);
                    packet.magneticField.timestamp = getHostTimestamp(packet.magneticField.tsDevice);
                    packet.magneticField.tsSystem = getTimestampSystem(data.timestamp);
                    packet.magneticField.sequence = data.reserved0;

                    break;
                case SENSOR_TYPE_GYROSCOPE_UNCALIBRATED: {
                    packet.gyroscope.x = data.uncalibrated_gyro.uncalib[0];
                    packet.gyroscope.y = data.uncalibrated_gyro.uncalib[1];
                    packet.gyroscope.z = data.uncalibrated_gyro.uncalib[2];
                    if(rotateGyroscopeUncalibrated) {
                        applyImuRotation(packet.gyroscope.x, packet.gyroscope.y, packet.gyroscope.z);
                    }
                    if(applyGyroscopeCalibration) {
                        dai::apply3x4CalibrationMatrix(imuCalibrationParams.gyroscope, packet.gyroscope.x, packet.gyroscope.y, packet.gyroscope.z);
                    }

                    packet.gyroscope.accuracy = dai::IMUReport::Accuracy::HIGH;
                    packet.gyroscope.tsDevice = getTimestamp(data.timestamp);
                    packet.gyroscope.timestamp = getHostTimestamp(packet.gyroscope.tsDevice);
                    packet.gyroscope.tsSystem = getTimestampSystem(data.timestamp);
                    packet.gyroscope.sequence = data.reserved0;

                    break;
                }
                default:
                    break;
            }

            if(slot) pushSample(*slot, getTimestamp(data.timestamp).get(), packet);
        }

        if(slot) {
            cv.notify_one();
        }

        previous_counter = data.reserved0;
        temp = temp + sizeof(sensors_event_t);

        if(temp >= end_ptr) {
            temp = shared_buff_ptr;
        }
    }

    {
        std::lock_guard<std::mutex> dataLock(imuMtx);
        readerStopped = true;
    }
    cv.notify_all();
}

std::string IMU::getIMUVersion() {
    int err = Probe();
    return detectedImu;
}
std::string IMU::getIMUFirmwareVersion() {
    int err = Probe();
    return firmwareVersion;
}
std::string IMU::getEmbeddedIMUFirmwareVersion() {
    int err = Probe();
    return latestAvailableFirmwareVersion;
}
void IMU::overrideConnectedIMU(const std::string& imu) {
    probed = true;
    detectedImu = imu;
}

bool IMU::daiToSensorConfig(const dai::IMUSensorConfig& src, ImuSensorConfig& dst) {  // UNCALIBRATED only: Qualcomm calibration can add unexpected transforms
    switch(src.sensorId) {
        case dai::IMUSensor::ACCELEROMETER_RAW:
        case dai::IMUSensor::ACCELEROMETER_UNCALIBRATED:
            dst.sensorType = SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "accel";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::ACCELEROMETER_CALIBRATED:
            dst.sensorType = SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "accel";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
            DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
        case dai::IMUSensor::LINEAR_ACCELERATION:
        case dai::IMUSensor::GRAVITY:
            DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
            return false;  // The device does not supply these deprecated sensors; the labels stay so that -Wswitch finds new sensors
        case dai::IMUSensor::GYROSCOPE_RAW:
            dst.sensorType = SENSOR_TYPE_GYROSCOPE_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "gyro";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::GYROSCOPE_CALIBRATED:
            dst.sensorType = SENSOR_TYPE_GYROSCOPE_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "gyro";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::GYROSCOPE_UNCALIBRATED:
            dst.sensorType = SENSOR_TYPE_GYROSCOPE_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "gyro";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::MAGNETOMETER_RAW:
            dst.sensorType = SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "mag";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::MAGNETOMETER_CALIBRATED:
            dst.sensorType = SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "mag";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::MAGNETOMETER_UNCALIBRATED:
            dst.sensorType = SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED;
            dst.streamConfig.sensorDataType = "mag";
            dst.streamConfig.channelType = SensorChannelType::STRUCTURED_MUX;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = false;
            dst.streamConfig.resampled = true;
            break;
        case dai::IMUSensor::ROTATION_VECTOR:
            dst.sensorType = SENSOR_TYPE_ROTATION_VECTOR;
            dst.streamConfig.sensorDataType = "rotv";
            dst.streamConfig.channelType = SensorChannelType::GENERIC;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = true;
            dst.streamConfig.resampled = false;
            break;
        case dai::IMUSensor::GAME_ROTATION_VECTOR:
            dst.sensorType = SENSOR_TYPE_ROTATION_VECTOR;
            dst.streamConfig.sensorDataType = "game_rv";
            dst.streamConfig.channelType = SensorChannelType::GENERIC;
            dst.streamConfig.sampleRateHz = src.reportRate;
            dst.streamConfig.calibrated = true;
            dst.streamConfig.resampled = false;
            break;
        case dai::IMUSensor::GEOMAGNETIC_ROTATION_VECTOR:
        case dai::IMUSensor::ARVR_STABILIZED_ROTATION_VECTOR:
        case dai::IMUSensor::ARVR_STABILIZED_GAME_ROTATION_VECTOR:
            return false;
        default:
            return false;
    }

    return true;
}

int IMU::Probe() {
    std::unique_lock<std::mutex> probeLock(imuMtx);

    if(probed) {
        return 0;
    }
    probed = true;

    detectedImu = "NONE";

    auto imuDescription = dai::gate::IMUDiscovery::getInstance().getIMUDescription();

    if(imuDescription.imuType != "NONE") {
        detectedImu = imuDescription.imuType;
        latestAvailableFirmwareVersion = firmwareVersion = DEFAULT_IMU_FW_VERSION;
    }

    return 0;
}

void IMU::buildStage1() {
    pLogger = logger.get();
}

void IMU::run() {
    using namespace std::chrono;
    logger->info("{} running on {}.", this->getName(), runOnHost() ? "host" : "device");

    if(instanceCount.exchange(true)) {
        throw std::runtime_error("There can be at most 1 instance of IMU node!");
    }

    auto imuDescription = dai::gate::IMUDiscovery::getInstance().getIMUDescription();
    imuCalibrationParams = getParentPipeline().getCalibrationData().getEepromData().imuCalibrationParams;
    imuRotationMatrix = getParentPipeline().getCalibrationData().getEepromData().imuExtrinsics.rotationMatrix;
    if(!dai::is3x3Matrix(imuRotationMatrix) || dai::isZeroRotationMatrix(imuRotationMatrix)) {
        imuRotationMatrix = dai::kIdentityRotationMatrix;
    }
    rotateAccelerometerUncalibrated = false;
    rotateGyroscopeUncalibrated = false;
    rotateMagnetometerUncalibrated = false;
    applyAccelerometerCalibration = false;
    applyGyroscopeCalibration = false;

    if(imuDescription.imuType == "NONE") {
        throw std::runtime_error("IMU not detected. Your board doesn't have IMU.");
    }

    int err = 0;
    initialReports.clear();
    reportIdsRequested.clear();

    bool mockInEnabled = mockIn.isConnected();

    int batchReportThreshold = properties.batchReportThreshold;
    int maxBatchReports = std::max(properties.batchReportThreshold, properties.maxBatchReports);
    std::vector<JoiningThread> activeProducerThreads;
    const std::unique_ptr<IMU, void (*)(IMU*)> stopProducersOnExit(this, [](IMU* imu) { imu->stop(); });
    auto imuDataOut = std::make_shared<dai::IMUData>();
    std::array<bool, REPORT_SLOTS> enabledReports{};

    if(!mockInEnabled) {
        err = Probe();
        if(err) {
            throw std::runtime_error(fmt::format("IMU not detected. Your board doesn't have IMU. {}, {}", err, __LINE__));
        }

        for(auto daicfg : properties.imuSensors) {
            if(daicfg.sensorId == dai::IMUSensor::ACCELEROMETER_CALIBRATED) {
                rotateAccelerometerUncalibrated = true;
                applyAccelerometerCalibration = true;
            } else if(daicfg.sensorId == dai::IMUSensor::ACCELEROMETER_UNCALIBRATED) {
                rotateAccelerometerUncalibrated = true;
            } else if(daicfg.sensorId == dai::IMUSensor::GYROSCOPE_CALIBRATED) {
                rotateGyroscopeUncalibrated = true;
                applyGyroscopeCalibration = true;
            } else if(daicfg.sensorId == dai::IMUSensor::GYROSCOPE_UNCALIBRATED) {
                rotateGyroscopeUncalibrated = true;
            } else if(daicfg.sensorId == dai::IMUSensor::MAGNETOMETER_CALIBRATED) {
                rotateMagnetometerUncalibrated = true;
            } else if(daicfg.sensorId == dai::IMUSensor::MAGNETOMETER_UNCALIBRATED) {
                rotateMagnetometerUncalibrated = true;
            }
            ImuSensorConfig sensorConfig;
            bool status = daiToSensorConfig(daicfg, sensorConfig);

            if(!status) {
                logger->warn("'{}' not supported.", std::to_string(static_cast<int>(daicfg.sensorId)));
                continue;
            }

            sensorConfig.sensorDirectChannel.lookupSensor(sensorConfig.streamConfig);
            if(sensorConfig.sensorDirectChannel.sensorsFound() == 0) {
                logger->warn("IMU sensor not detected. Your board does not requested sensor type {}", static_cast<int>(daicfg.sensorId));
                continue;
            }

            if(reportIdsRequested.count(sensorConfig.sensorType) != 0) {
                logger->warn("'{}' was requested multiple times, only the first config is applied.", sensorConfig.sensorType);
                continue;
            }
            reportIdsRequested.insert(sensorConfig.sensorType);
            initialReports.push_back(std::move(sensorConfig));
            if(const auto slot = reportSlot(initialReports.back().sensorType)) enabledReports[*slot] = true;
        }

        if(initialReports.size() == 0) {
            throw std::runtime_error("You didn't enable any sensor reports for IMU.");
        }

        for(auto i = 0; i < initialReports.size(); i++) {
            int ret = initialReports.at(i).sensorDirectChannel.queryAttributes(initialReports.at(i).streamConfig);
            if(ret) {
                logger->warn("Failed to get sensor {} attributes", initialReports.at(i).streamConfig.sensorDataType);
                continue;
            }
            initialReports.at(i).sensorDirectChannel.adjustSampleRate(initialReports.at(i).streamConfig.sampleRateHz,
                                                                      initialReports.at(i).streamConfig.resampled);

            if(initialReports.at(i).streamConfig.sampleRateHz > initialReports.at(i).sensorDirectChannel.supportedSampleRates().back()) {
                logger->warn("Max sample rate for {} sensor is: {} Hz. Configured to max sample rate available.",
                             initialReports.at(i).streamConfig.sensorDataType,
                             initialReports.at(i).sensorDirectChannel.supportedSampleRates().back());
            }
        }

        for(auto i = 0; i < initialReports.size(); i++) {
            char* shared_buff_ptr;
            shared_buff_ptr = initialReports.at(i).sensorDirectChannel.startStreaming(initialReports.at(i).streamConfig);
            if(NULL == shared_buff_ptr) {
                logger->warn("Failed to start sensor {} streaming", initialReports.at(i).streamConfig.sensorDataType);
                continue;
            }

            const size_t sharedBufferSize = SensorDirectChannel::sharedBufferSize();
            memset(shared_buff_ptr, 0, sharedBufferSize);

            std::thread producerThread =
                (initialReports.at(i).streamConfig.channelType == SensorChannelType::GENERIC)
                    ? std::thread(&IMU::readGenericDataProducer, this, shared_buff_ptr, sharedBufferSize, initialReports.at(i).streamConfig.sampleRateHz)
                    : std::thread(&IMU::readMuxedDataProducer, this, shared_buff_ptr, sharedBufferSize, initialReports.at(i).streamConfig.sampleRateHz);

            activeProducerThreads.push_back(std::move(producerThread));
        }
    }

    unsigned int sampleCnt = 0;
    std::int64_t messageSequence = 0;
    while(mainLoop()) {
        auto tAbsoluteBeginning = steady_clock::now();
        if(mockInEnabled) {
            std::shared_ptr<dai::IMUData> inPackets = nullptr;
            {
                auto blockEvent = this->inputBlockEvent();
                inPackets = mockIn.get<dai::IMUData>();
            }
            auto tGotInput = steady_clock::now();
            if(!inPackets) {
                throw std::runtime_error("Received message is not IMUData");
            }
            auto tProcessed = steady_clock::now();
            {
                auto blockEvent = this->outputBlockEvent();
                out.send(inPackets);
            }
            auto tAbsoluteEnd = steady_clock::now();
            dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
        } else {
            {
                dai::IMUPacket packet;
                std::unique_lock<std::mutex> dataLock(imuMtx);
                bool taken = takeSlowestWithNearestSamples(enabledReports, packet);
                while(!taken && !readerStopped) {
                    cv.wait(dataLock);
                    taken = takeSlowestWithNearestSamples(enabledReports, packet);
                }
                if(!taken) {
                    continue;
                }

                imuDataOut->packets.push_back(packet);
                ++sampleCnt;
            }
            auto tGotInput = steady_clock::now();
            if(sampleCnt >= maxBatchReports) {
                if(!isRunning()) {
                    break;
                }
                setTimestampFromPackets(imuDataOut);
                imuDataOut->setSequenceNum(messageSequence++);
                auto tProcessed = steady_clock::now();
                {
                    auto blockEvent = this->outputBlockEvent();
                    out.send(imuDataOut);
                }
                auto tAbsoluteEnd = steady_clock::now();
                dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

                imuDataOut = std::make_shared<dai::IMUData>();
                sampleCnt = 0;
            } else if(sampleCnt >= batchReportThreshold) {
                if(!isRunning()) {
                    break;
                }
                setTimestampFromPackets(imuDataOut);
                imuDataOut->setSequenceNum(messageSequence++);
                auto tProcessed = steady_clock::now();
                bool sent = false;
                {
                    auto blockEvent = this->outputBlockEvent();
                    sent = out.trySend(imuDataOut);
                }
                auto tAbsoluteEnd = steady_clock::now();
                dai::gate::logTiming(logger, this->getName(), tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);

                if(!sent) {
                    logger->warn("Host is reading IMU packets too slowly, increase batchReportThreshold");
                } else {
                    imuDataOut = std::make_shared<dai::IMUData>();
                    sampleCnt = 0;
                }
            }
        }
    }

    if(!mockInEnabled) {
        for(auto i = 0; i < initialReports.size(); i++) {
            activeProducerThreads.at(i).join();
            initialReports.at(i).sensorDirectChannel.stopStreaming(initialReports.at(i).streamConfig.calibrated, initialReports.at(i).streamConfig.resampled);
            initialReports.at(i).sensorDirectChannel.cleanup();
        }
    }
}

}  // namespace gate
}  // namespace dai
