#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <random>
#include <vector>

#include "utility/HealthMonitor.hpp"

using dai::HealthStatus;
using dai::utility::SensorMonitor;
using std::chrono::milliseconds;
using std::chrono::seconds;

namespace {

const SensorMonitor::TimePoint START{seconds(1000)};

dai::ImgFrame makeFrame(int base, unsigned seed) {
    constexpr unsigned WIDTH = 640, HEIGHT = 400;
    std::mt19937 rng(seed);
    std::vector<std::uint8_t> data(std::size_t{WIDTH} * HEIGHT);
    for(std::size_t i = 0; i < data.size(); ++i) data[i] = static_cast<std::uint8_t>(base == 0 ? rng() % 2 : base + i % WIDTH / 8 + rng() % 4);
    dai::ImgFrame frame;
    frame.setType(dai::ImgFrame::Type::GRAY8);
    frame.setSize(WIDTH, HEIGHT);
    frame.setData(data);
    return frame;
}

dai::PartHealth identity(dai::HealthPart part) {
    dai::PartHealth health;
    health.part = part;
    health.socket = part == dai::HealthPart::CAMERA ? dai::CameraBoardSocket::CAM_B : dai::CameraBoardSocket::AUTO;
    return health;
}

}  // namespace

TEST_CASE("A camera problem is reported after it lasts for a whole window and cleared after it is gone") {
    SensorMonitor monitor(identity(dai::HealthPart::CAMERA), 10.0f);
    monitor.restart(START);
    const int stream = 0;
    auto now = START;
    const auto run = [&](int base, bool frozen, seconds duration) {
        const auto good = makeFrame(base, 1);
        for(const auto end = now + duration; now < end; now += milliseconds(500)) {
            monitor.onMessage(&stream, frozen ? good : makeFrame(base, static_cast<unsigned>(now.time_since_epoch() / milliseconds(500))), now);
        }
        return monitor.evaluate(now);
    };

    CHECK(run(60, false, seconds(5)).status == HealthStatus::UNKNOWN);
    CHECK(run(60, false, seconds(7)).status == HealthStatus::GOOD);
    CHECK(run(0, false, seconds(5)).status == HealthStatus::GOOD);

    const auto black = run(0, false, seconds(20));
    CHECK(black.status == HealthStatus::WARNING);
    CHECK_THAT(black.message, Catch::Matchers::ContainsSubstring("CAM_B is black"));
    CHECK(run(60, false, seconds(21)).status == HealthStatus::GOOD);

    const auto frozen = run(60, true, seconds(21));
    CHECK(frozen.status == HealthStatus::WARNING);
    CHECK_THAT(frozen.message, Catch::Matchers::ContainsSubstring("does not change"));
}

TEST_CASE("Two streams of one camera are not compared with each other") {
    SensorMonitor monitor(identity(dai::HealthPart::CAMERA), 10.0f);
    monitor.restart(START);
    const int streams[2] = {};
    const auto frozen = makeFrame(60, 1);
    const auto otherFrozen = makeFrame(90, 2);
    auto now = START;
    for(int i = 0; i < 60; ++i, now += milliseconds(500)) {
        monitor.onMessage(&streams[0], frozen, now);
        monitor.onMessage(&streams[1], otherFrozen, now);
    }
    CHECK(monitor.evaluate(now).status == HealthStatus::WARNING);
}

TEST_CASE("Silence is reported, but not for a slow camera or a busy application") {
    const auto part = dai::HealthPart::CAMERA;
    SensorMonitor fast(identity(part), 30.0f);
    SensorMonitor slow(identity(part), 0.1f);
    SensorMonitor busy(identity(part), 30.0f);
    for(auto* monitor : {&fast, &slow, &busy}) monitor->restart(START);
    busy.postponeSilence(START + seconds(9));

    const auto now = START + seconds(12);
    CHECK(fast.evaluate(now).status == HealthStatus::WARNING);
    CHECK_THAT(fast.evaluate(now).message, Catch::Matchers::ContainsSubstring("CAM_B sends no data"));
    CHECK(slow.evaluate(now).status == HealthStatus::UNKNOWN);
    CHECK(busy.evaluate(now).status == HealthStatus::UNKNOWN);
    CHECK(slow.evaluate(START + seconds(31)).status == HealthStatus::WARNING);
}

TEST_CASE("A stuck IMU is reported, a disabled gyroscope is not") {
    SensorMonitor monitor(identity(dai::HealthPart::IMU), 0.0f);
    monitor.restart(START);
    const bool stuck = GENERATE(false, true);
    const int stream = 0;
    auto now = START;
    for(int i = 0; i < 150; ++i, now += milliseconds(100)) {
        dai::IMUPacket packet;
        packet.acceleroMeter.y = 9.81f + (stuck ? 0.0f : 0.01f * static_cast<float>(i % 3));
        packet.acceleroMeter.tsDevice.sec = 1 + i;
        dai::IMUData message;
        message.packets.push_back(packet);
        monitor.onMessage(&stream, message, now);
    }
    CHECK(monitor.evaluate(now).status == (stuck ? HealthStatus::WARNING : HealthStatus::GOOD));
}
