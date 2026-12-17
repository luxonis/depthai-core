#include "IMU.hpp"

#include <unistd.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

#include "Timesync.hpp"
#include "depthai/common/Timestamp.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "pipeline/NodeTiming.hpp"
#include "utilities/ClockOffset.hpp"
#include "utilities/MatrixUtils.hpp"
#include "utility/ImuPacketAssembler.hpp"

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

static std::mutex packetMtx;  // Guards the state below; file scope is safe only with the single instance that IMU::instanceCount enforces in run()
static dai::utility::ImuPacketAssembler packetAssembler;  // The producer threads add samples; run() sends the packets that they complete
static std::deque<dai::IMUPacket> completedPackets;
static size_t droppedPackets = 0;
static bool readerStopped = false;
static std::condition_variable cv;
static size_t maxCompletedPackets = 1;  // While run() is blocked in send(); more would only delay the packets when the host stays slow

static dai::ImuCalibrationParams imuCalibrationParams = {};
static std::vector<std::vector<float>> imuRotationMatrix = dai::kIdentityRotationMatrix;
static bool rotateAccelerometerUncalibrated = false;
static bool rotateGyroscopeUncalibrated = false;
static bool rotateMagnetometerUncalibrated = false;
static bool applyAccelerometerCalibration = false;
static bool applyGyroscopeCalibration = false;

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
using ImuReport = dai::utility::ImuPacketAssembler::Report;
static constexpr std::array<ImuReport, 4> ALL_REPORTS = {ImuReport::ACCELEROMETER, ImuReport::GYROSCOPE, ImuReport::MAGNETOMETER, ImuReport::ROTATION_VECTOR};

static const char* reportName(ImuReport report) {
    switch(report) {
        case ImuReport::ACCELEROMETER:
            return "accelerometer";
        case ImuReport::GYROSCOPE:
            return "gyroscope";
        case ImuReport::MAGNETOMETER:
            return "magnetometer";
        case ImuReport::ROTATION_VECTOR:
            return "rotation vector";
    }
    return "";
}

static useconds_t pollIntervalUs(uint32_t sampleRateHz) {  // A quarter period: the sensor can run faster than requested, and a late read gives a burst
    return 250000 / std::max<uint32_t>(sampleRateHz, 1);
}

static void setReportTiming(dai::IMUReport& report, uint64_t sensorTimestampNs) {
    report.accuracy = dai::IMUReport::Accuracy::HIGH;
    report.tsDevice = getTimestamp(sensorTimestampNs);
    report.timestamp = getHostTimestamp(report.tsDevice);
    report.tsSystem = getTimestampSystem(sensorTimestampNs);
}

template <typename Report>
static void addSample(const Report& report) {
    bool completed = false;
    {
        std::lock_guard<std::mutex> dataLock(packetMtx);
        packetAssembler.add(report, [&completed](const dai::IMUPacket& packet) {
            if(completedPackets.size() >= maxCompletedPackets) {
                completedPackets.pop_front();
                ++droppedPackets;
            }
            completedPackets.push_back(packet);
            completed = true;
        });
    }
    if(completed) {
        cv.notify_one();
    }
}

void IMU::readGenericDataProducer(char* shared_buff_ptr, size_t sharedBuffSize, uint32_t sampleRateHz) {
    if(nullptr == shared_buff_ptr) {
        return;
    }

    SensorEventReader reader(shared_buff_ptr, sharedBuffSize);
    SensorSample sample;

    while(isRunning()) {
        const SensorEventReader::Status status = reader.next(sample);

        if(status == SensorEventReader::Status::NO_EVENT) {
            usleep(pollIntervalUs(sampleRateHz));
            continue;
        }

        if(status == SensorEventReader::Status::SAMPLE) {
            dai::IMUReportRotationVectorWAcc rotationVector;
            rotationVector.i = sample.data[0];
            rotationVector.j = sample.data[1];
            rotationVector.k = sample.data[2];
            rotationVector.real = sample.data[3];
            applyImuRotationToQuaternion(rotationVector.i, rotationVector.j, rotationVector.k, rotationVector.real);
            rotationVector.rotationVectorAccuracy = 0;
            setReportTiming(rotationVector, sample.timestamp);
            addSample(rotationVector);
        }
    }

    {
        std::lock_guard<std::mutex> dataLock(packetMtx);
        readerStopped = true;
    }
    cv.notify_all();
}

void IMU::readMuxedDataProducer(char* shared_buff_ptr, size_t sharedBuffSize, uint32_t sampleRateHz) {
    if(nullptr == shared_buff_ptr) return;

    int previous_counter = 0;
    char* temp = shared_buff_ptr;
    char* end_ptr = shared_buff_ptr + sharedBuffSize;

    while(isRunning()) {
        sensors_event_t data = *reinterpret_cast<const sensors_event_t*>(temp);

        if(previous_counter >= data.reserved0) {
            usleep(pollIntervalUs(sampleRateHz));
            continue;
        }

        switch(data.type) {
            case SENSOR_TYPE_ACCELEROMETER: {  // Not used: calibration is applied on the Luxonis side, not taken from Qualcomm
                dai::IMUReportAccelerometer accelerometer;
                accelerometer.x = data.acceleration.x;
                accelerometer.y = data.acceleration.y;
                accelerometer.z = data.acceleration.z;
                applyImuRotation(accelerometer.x, accelerometer.y, accelerometer.z);
                dai::apply3x4CalibrationMatrix(imuCalibrationParams.accelerometer, accelerometer.x, accelerometer.y, accelerometer.z);
                accelerometer.sequence = data.reserved0;
                setReportTiming(accelerometer, data.timestamp);
                addSample(accelerometer);
                break;
            }
            case SENSOR_TYPE_MAGNETIC_FIELD: {  // Not used: calibration is applied on the Luxonis side, not taken from Qualcomm
                dai::IMUReportMagneticField magneticField;
                magneticField.x = data.magnetic.x;
                magneticField.y = data.magnetic.y;
                magneticField.z = data.magnetic.z;
                applyImuRotation(magneticField.x, magneticField.y, magneticField.z);
                magneticField.sequence = data.reserved0;
                setReportTiming(magneticField, data.timestamp);
                addSample(magneticField);
                break;
            }
            case SENSOR_TYPE_GYROSCOPE: {  // Not used: calibration is applied on the Luxonis side, not taken from Qualcomm
                dai::IMUReportGyroscope gyroscope;
                gyroscope.x = data.gyro.x;
                gyroscope.y = data.gyro.y;
                gyroscope.z = data.gyro.z;
                applyImuRotation(gyroscope.x, gyroscope.y, gyroscope.z);
                dai::apply3x4CalibrationMatrix(imuCalibrationParams.gyroscope, gyroscope.x, gyroscope.y, gyroscope.z);
                gyroscope.sequence = data.reserved0;
                setReportTiming(gyroscope, data.timestamp);
                addSample(gyroscope);
                break;
            }
            case SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED: {
                dai::IMUReportAccelerometer accelerometer;
                accelerometer.x = data.uncalibrated_accelerometer.uncalib[0];
                accelerometer.y = data.uncalibrated_accelerometer.uncalib[1];
                accelerometer.z = data.uncalibrated_accelerometer.uncalib[2];
                if(rotateAccelerometerUncalibrated) {
                    applyImuRotation(accelerometer.x, accelerometer.y, accelerometer.z);
                }
                if(applyAccelerometerCalibration) {
                    dai::apply3x4CalibrationMatrix(imuCalibrationParams.accelerometer, accelerometer.x, accelerometer.y, accelerometer.z);
                }
                accelerometer.sequence = data.reserved0;
                setReportTiming(accelerometer, data.timestamp);
                addSample(accelerometer);
                break;
            }
            case SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED: {
                dai::IMUReportMagneticField magneticField;
                magneticField.x = data.uncalibrated_magnetic.uncalib[0];
                magneticField.y = data.uncalibrated_magnetic.uncalib[1];
                magneticField.z = data.uncalibrated_magnetic.uncalib[2];
                if(rotateMagnetometerUncalibrated) {
                    applyImuRotation(magneticField.x, magneticField.y, magneticField.z);
                }
                magneticField.sequence = data.reserved0;
                setReportTiming(magneticField, data.timestamp);
                addSample(magneticField);
                break;
            }
            case SENSOR_TYPE_GYROSCOPE_UNCALIBRATED: {
                dai::IMUReportGyroscope gyroscope;
                gyroscope.x = data.uncalibrated_gyro.uncalib[0];
                gyroscope.y = data.uncalibrated_gyro.uncalib[1];
                gyroscope.z = data.uncalibrated_gyro.uncalib[2];
                if(rotateGyroscopeUncalibrated) {
                    applyImuRotation(gyroscope.x, gyroscope.y, gyroscope.z);
                }
                if(applyGyroscopeCalibration) {
                    dai::apply3x4CalibrationMatrix(imuCalibrationParams.gyroscope, gyroscope.x, gyroscope.y, gyroscope.z);
                }
                gyroscope.sequence = data.reserved0;
                setReportTiming(gyroscope, data.timestamp);
                addSample(gyroscope);
                break;
            }
            default:
                break;
        }

        previous_counter = data.reserved0;
        temp = temp + sizeof(sensors_event_t);

        if(temp >= end_ptr) {
            temp = shared_buff_ptr;
        }
    }

    {
        std::lock_guard<std::mutex> dataLock(packetMtx);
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
    std::vector<std::thread> activeProducerThreads;
    std::vector<std::pair<size_t, char*>> streamingReports;  // Index into initialReports and shared buffer of each stream that started
    auto imuDataOut = std::make_shared<dai::IMUData>();
    {
        std::lock_guard<std::mutex> dataLock(packetMtx);
        packetAssembler.clear();
        completedPackets.clear();
        droppedPackets = 0;
        readerStopped = false;
    }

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
            } else if(initialReports.at(i).streamConfig.resampled) {  // The sensor hub rounds a rate up to one it supports and delivers that rate
                const auto& rates = initialReports.at(i).sensorDirectChannel.supportedSampleRates();
                const auto requested = static_cast<int>(initialReports.at(i).streamConfig.sampleRateHz);
                const auto native = std::find_if(rates.begin(), rates.end(), [requested](int rate) { return rate >= requested; });
                if(native != rates.end() && *native != requested) {
                    const auto& sensor = initialReports.at(i).streamConfig.sensorDataType;
                    logger->info("The {} sensor does not support {} Hz, it samples at {} Hz", sensor, requested, *native);
                }
            }
        }

        uint32_t maxRateHz = 0;
        for(auto i = 0; i < initialReports.size(); i++) {  // All streams start before the producers, so that the assembler has each report and rate first
            auto& report = initialReports.at(i);
            char* shared_buff_ptr = report.sensorDirectChannel.startStreaming(report.streamConfig);
            if(NULL == shared_buff_ptr) {
                logger->warn("Failed to start sensor {} streaming", report.streamConfig.sensorDataType);
                continue;
            }
            memset(shared_buff_ptr, 0, SensorDirectChannel::sharedBufferSize());
            streamingReports.emplace_back(i, shared_buff_ptr);

            uint32_t rateHz = report.streamConfig.sampleRateHz;
            const auto& supportedRates = report.sensorDirectChannel.supportedSampleRates();
            if(!supportedRates.empty() && supportedRates.back() > 0 && rateHz > static_cast<uint32_t>(supportedRates.back())) {
                rateHz = static_cast<uint32_t>(supportedRates.back());
            }
            maxRateHz = std::max(maxRateHz, rateHz);
            std::lock_guard<std::mutex> dataLock(packetMtx);
            switch(report.sensorType) {
                case SENSOR_TYPE_ACCELEROMETER:
                case SENSOR_TYPE_ACCELEROMETER_UNCALIBRATED:
                    packetAssembler.enable(dai::utility::ImuPacketAssembler::Report::ACCELEROMETER, rateHz);
                    break;
                case SENSOR_TYPE_GYROSCOPE:
                case SENSOR_TYPE_GYROSCOPE_UNCALIBRATED:
                    packetAssembler.enable(dai::utility::ImuPacketAssembler::Report::GYROSCOPE, rateHz);
                    break;
                case SENSOR_TYPE_MAGNETIC_FIELD:
                case SENSOR_TYPE_MAGNETIC_FIELD_UNCALIBRATED:
                    packetAssembler.enable(dai::utility::ImuPacketAssembler::Report::MAGNETOMETER, rateHz);
                    break;
                case SENSOR_TYPE_ROTATION_VECTOR:
                    packetAssembler.enable(dai::utility::ImuPacketAssembler::Report::ROTATION_VECTOR, rateHz);
                    break;
                default:
                    break;
            }
        }

        if(streamingReports.empty()) {
            for(auto& report : initialReports) {
                report.sensorDirectChannel.cleanup();
            }
            throw std::runtime_error("None of the requested IMU sensors started streaming.");
        }
        {
            std::lock_guard<std::mutex> dataLock(packetMtx);
            const size_t batchPackets = 2 * static_cast<size_t>(std::max(maxBatchReports, 1));
            maxCompletedPackets = std::max(batchPackets, static_cast<size_t>(maxRateHz / 4));  // About 0.25 s of the fastest report
        }

        for(const auto& [i, shared_buff_ptr] : streamingReports) {
            const auto& streamConfig = initialReports.at(i).streamConfig;
            const size_t sharedBufferSize = SensorDirectChannel::sharedBufferSize();
            std::thread producerThread = (streamConfig.channelType == SensorChannelType::GENERIC)
                                             ? std::thread(&IMU::readGenericDataProducer, this, shared_buff_ptr, sharedBufferSize, streamConfig.sampleRateHz)
                                             : std::thread(&IMU::readMuxedDataProducer, this, shared_buff_ptr, sharedBufferSize, streamConfig.sampleRateHz);

            activeProducerThreads.push_back(std::move(producerThread));
        }
    }

    auto lastDropWarning = steady_clock::now() - seconds(1);
    size_t droppedSinceWarning = 0;
    std::array<bool, ALL_REPORTS.size()> absentWarned{};
    unsigned int sampleCnt = 0;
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
            std::array<bool, ALL_REPORTS.size()> absentNow{};
            {
                std::unique_lock<std::mutex> dataLock(packetMtx);
                cv.wait(dataLock, []() { return readerStopped || !completedPackets.empty(); });
                droppedSinceWarning += std::exchange(droppedPackets, 0);
                if(completedPackets.empty()) {
                    continue;
                }
                imuDataOut->packets.push_back(std::move(completedPackets.front()));
                completedPackets.pop_front();
                ++sampleCnt;
                for(size_t r = 0; r < ALL_REPORTS.size(); r++) {
                    if(!absentWarned[r] && packetAssembler.isAbsent(ALL_REPORTS[r])) {
                        absentWarned[r] = true;
                        absentNow[r] = true;
                    }
                }
            }
            for(size_t r = 0; r < ALL_REPORTS.size(); r++) {
                if(absentNow[r]) {
                    logger->warn("The {} report delivered no sample for {} s, the packets go on without it",
                                 reportName(ALL_REPORTS[r]),
                                 dai::utility::ImuPacketAssembler::ABSENT_AFTER_SECONDS);
                }
            }
            if(droppedSinceWarning > 0 && steady_clock::now() - lastDropWarning >= seconds(1)) {
                logger->warn("Dropped {} IMU packets because the host reads them too slowly", droppedSinceWarning);
                droppedSinceWarning = 0;
                lastDropWarning = steady_clock::now();
            }
            auto tGotInput = steady_clock::now();
            if(sampleCnt >= maxBatchReports) {
                if(!isRunning()) {
                    break;
                }
                setTimestampFromPackets(imuDataOut);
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
        for(auto& producerThread : activeProducerThreads) {
            producerThread.join();
        }
        for(const auto& [i, shared_buff_ptr] : streamingReports) {  // Only a stream that started is stopped
            auto& report = initialReports.at(i);
            report.sensorDirectChannel.stopStreaming(report.streamConfig.calibrated, report.streamConfig.resampled);
        }
        for(auto& report : initialReports) {
            report.sensorDirectChannel.cleanup();
        }
    }
}

}  // namespace gate
}  // namespace dai
