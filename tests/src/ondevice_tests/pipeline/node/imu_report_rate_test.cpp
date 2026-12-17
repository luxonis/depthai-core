#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"

namespace {

enum class Field { ACCELEROMETER, GYROSCOPE, MAGNETOMETER, ROTATION_VECTOR };

const dai::IMUReport& reportOf(const dai::IMUPacket& packet, Field field) {
    switch(field) {
        case Field::ACCELEROMETER:
            return packet.acceleroMeter;
        case Field::GYROSCOPE:
            return packet.gyroscope;
        case Field::MAGNETOMETER:
            return packet.magneticField;
        case Field::ROTATION_VECTOR:
            return packet.rotationVector;
    }
    return packet.acceleroMeter;
}

const char* nameOf(Field field) {
    switch(field) {
        case Field::ACCELEROMETER:
            return "accelerometer";
        case Field::GYROSCOPE:
            return "gyroscope";
        case Field::MAGNETOMETER:
            return "magnetometer";
        case Field::ROTATION_VECTOR:
            return "rotation vector";
    }
    return "";
}

struct ReportStats {
    std::vector<std::chrono::nanoseconds> timestamps;  // Device timestamp of each new sample
    int64_t missingSamples = 0;                        // From the gaps in the sequence numbers
    int repeats = 0;                                   // Packets that have the previous sample again
    int zeroTimestamps = 0;
    int backwards = 0;

    double rateHz() const {
        if(timestamps.size() < 2) return 0.0;
        const double seconds = std::chrono::duration<double>(timestamps.back() - timestamps.front()).count();
        return seconds > 0.0 ? static_cast<double>(timestamps.size() - 1) / seconds : 0.0;
    }
};

struct Measurement {
    size_t packets = 0;
    std::map<Field, ReportStats> reports;
};

std::string connectedImu(dai::Pipeline& p) {
    const auto imu = p.getDefaultDevice()->getConnectedIMU();
    return imu == "NONE" ? std::string() : imu;
}

Measurement measure(dai::Pipeline& p, const std::vector<std::pair<dai::IMUSensor, Field>>& sensors, const std::vector<uint32_t>& rates) {
    auto imu = p.create<dai::node::IMU>();
    for(size_t i = 0; i < sensors.size(); i++) {
        imu->enableIMUSensor(sensors[i].first, rates[i]);
    }
    imu->setBatchReportThreshold(1);
    imu->setMaxBatchReports(10);
    auto queue = imu->out.createOutputQueue(64, true);
    p.start();

    // The window starts at the first packet (an RVC4 pipeline takes seconds to start) and skips the first 0.5 s
    bool timedOut = false;
    REQUIRE(queue->get<dai::IMUData>(std::chrono::seconds(10), timedOut) != nullptr);
    REQUIRE_FALSE(timedOut);
    const auto start = std::chrono::steady_clock::now();
    const auto measureFrom = start + std::chrono::milliseconds(500);
    const auto measureUntil = measureFrom + std::chrono::seconds(3);

    Measurement m;
    std::map<Field, std::pair<std::chrono::nanoseconds, int32_t>> last;
    while(std::chrono::steady_clock::now() < measureUntil) {
        auto data = queue->get<dai::IMUData>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(data != nullptr);
        if(std::chrono::steady_clock::now() < measureFrom) continue;
        for(const auto& packet : data->packets) {
            m.packets++;
            for(const auto& sensor : sensors) {
                const auto& report = reportOf(packet, sensor.second);
                auto& stats = m.reports[sensor.second];
                const auto ts = std::chrono::duration_cast<std::chrono::nanoseconds>(report.getTimestampDevice().time_since_epoch());
                if(ts.count() == 0) {
                    stats.zeroTimestamps++;
                    continue;
                }
                const auto key = std::make_pair(ts, report.sequence);
                auto previous = last.find(sensor.second);
                if(previous != last.end() && previous->second == key) {
                    stats.repeats++;
                    continue;
                }
                if(previous != last.end()) {
                    if(ts < previous->second.first) stats.backwards++;
                    if(report.sequence > previous->second.second + 1) stats.missingSamples += report.sequence - previous->second.second - 1;
                }
                last[sensor.second] = key;
                stats.timestamps.push_back(ts);
            }
        }
    }
    p.stop();
    return m;
}

void checkRates(const std::vector<std::pair<dai::IMUSensor, Field>>& sensors, const std::vector<uint32_t>& rates) {
    dai::Pipeline p;
    if(p.isHolisticReplayEnabled()) {
        SKIP("A replay sends the recorded packets");
    }
    const auto imuName = connectedImu(p);
    if(imuName.empty()) {
        SKIP("The device has no IMU");
    }
    for(const auto& sensor : sensors) {
        if(imuName == "BMI270" && sensor.second == Field::MAGNETOMETER) {
            SKIP("BMI270 has no magnetometer");
        }
        if(imuName == "BMI270" && sensor.second == Field::ROTATION_VECTOR) {
            SKIP("BMI270 has no rotation vector");
        }
    }
    CAPTURE(imuName);
    const auto platform = p.getDefaultDevice()->getPlatform();

    const auto m = measure(p, sensors, rates);
    for(const auto& sensor : sensors) {
        if(sensor.second == Field::MAGNETOMETER && m.reports.at(sensor.second).timestamps.empty() && platform == dai::Platform::RVC4) {
            SKIP("The device has no magnetometer");  // The RVC4 node streams the other reports without it; an RVC2 BNO08x has one
        }
    }

    uint32_t maxRate = 0;
    double fastestMeasured = 0.0;
    for(size_t i = 0; i < sensors.size(); i++) {
        const auto& stats = m.reports.at(sensors[i].second);
        const double rate = stats.rateHz();
        INFO(nameOf(sensors[i].second) << ": requested " << rates[i] << " Hz, " << stats.timestamps.size() << " samples at " << rate << " Hz, " << stats.repeats
                                       << " repeats, " << stats.missingSamples << " missing samples");
        // Each report keeps its rate: a sensor rounds the requested rate to one it supports (BMI270 down, BNO08x and LSM6DSV up)
        CHECK(rate > rates[i] * 0.75);
        CHECK(rate < rates[i] * 1.5);
        CHECK(stats.zeroTimestamps == 0);
        CHECK(stats.backwards == 0);
        CHECK(stats.missingSamples <= static_cast<int64_t>(stats.timestamps.size() / 50));
        maxRate = std::max(maxRate, rates[i]);
        fastestMeasured = std::max(fastestMeasured, rate);
    }
    // About one packet for each sample of the fastest report; a slower report repeats its last sample in between
    INFO(m.packets << " packets");
    for(size_t i = 0; i < sensors.size(); i++) {
        if(rates[i] * 2 <= maxRate) {
            CHECK(m.reports.at(sensors[i].second).repeats > 0);
        }
    }
    const double packetRate = static_cast<double>(m.packets) / 3.0;
    CHECK(packetRate > fastestMeasured * 0.8);
    CHECK(packetRate < fastestMeasured * 1.3);
}

}  // namespace

TEST_CASE("IMU accelerometer at 400 Hz and gyroscope at 100 Hz keep their rates") {
    checkRates({{dai::IMUSensor::ACCELEROMETER_RAW, Field::ACCELEROMETER}, {dai::IMUSensor::GYROSCOPE_RAW, Field::GYROSCOPE}}, {400, 100});
}

TEST_CASE("IMU accelerometer at 100 Hz and gyroscope at 400 Hz keep their rates") {
    checkRates({{dai::IMUSensor::ACCELEROMETER_RAW, Field::ACCELEROMETER}, {dai::IMUSensor::GYROSCOPE_RAW, Field::GYROSCOPE}}, {100, 400});
}

TEST_CASE("IMU accelerometer and gyroscope in the IMU frame at 480 Hz and 400 Hz keep their rates") {
    checkRates({{dai::IMUSensor::ACCELEROMETER_UNCALIBRATED, Field::ACCELEROMETER}, {dai::IMUSensor::GYROSCOPE_UNCALIBRATED, Field::GYROSCOPE}}, {480, 400});
}

TEST_CASE("IMU rotation vector at 100 Hz keeps its rate next to the accelerometer at 400 Hz") {
    checkRates({{dai::IMUSensor::ACCELEROMETER_RAW, Field::ACCELEROMETER}, {dai::IMUSensor::ROTATION_VECTOR, Field::ROTATION_VECTOR}}, {400, 100});
}

TEST_CASE("IMU magnetometer at a lower rate does not slow down the accelerometer and gyroscope") {
    checkRates({{dai::IMUSensor::ACCELEROMETER_RAW, Field::ACCELEROMETER},
                {dai::IMUSensor::GYROSCOPE_RAW, Field::GYROSCOPE},
                {dai::IMUSensor::MAGNETOMETER_RAW, Field::MAGNETOMETER}},
               {200, 200, 50});
}
