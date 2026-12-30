#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <random>
#include <vector>

#include "utility/SensorHealth.hpp"

using dai::utility::ImageHealth;
using dai::utility::ImageHealthCheck;

namespace {

constexpr unsigned WIDTH = 1280;
constexpr unsigned HEIGHT = 800;

dai::ImgFrame makeFrame(dai::ImgFrame::Type type, int base, int range, double noise, unsigned seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> gauss(0.0, noise);
    const std::size_t luma = std::size_t{WIDTH} * HEIGHT;
    std::vector<std::uint8_t> data(type == dai::ImgFrame::Type::NV12 ? luma * 3 / 2 : luma, 128);
    for(unsigned y = 0; y < HEIGHT; ++y) {
        for(unsigned x = 0; x < WIDTH; ++x) {
            const double value = base + (range > 0 ? static_cast<int>(x) * range / static_cast<int>(WIDTH) : 0) + (noise > 0.0 ? gauss(rng) : 0.0);
            data[y * WIDTH + x] = static_cast<std::uint8_t>(std::clamp(value, 0.0, 255.0));
        }
    }
    dai::ImgFrame frame;
    frame.setType(type);
    frame.setSize(WIDTH, HEIGHT);
    frame.setData(data);
    return frame;
}

std::vector<dai::IMUPacket> makePackets(float gravity, float noise) {
    std::mt19937 rng(3);
    std::uniform_real_distribution<float> jitter(-noise, noise);
    std::vector<dai::IMUPacket> packets(100);
    for(auto& packet : packets) {
        packet.acceleroMeter.x = jitter(rng);
        packet.acceleroMeter.y = gravity + jitter(rng);
        packet.acceleroMeter.z = jitter(rng);
        packet.gyroscope.x = jitter(rng);
        packet.gyroscope.y = jitter(rng);
        packet.gyroscope.z = jitter(rng);
    }
    return packets;
}

}  // namespace

TEST_CASE("Image health tells apart good, black, blank and frozen cameras") {
    const auto type = GENERATE(dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::NV12);
    ImageHealthCheck check;
    REQUIRE(check.result() == ImageHealth::UNKNOWN);

    SECTION("a normal scene with sensor noise") {
        check.add(makeFrame(type, 40, 100, 1.5, 1));
        REQUIRE(check.result() == ImageHealth::FROZEN);
        check.add(makeFrame(type, 40, 100, 1.5, 2));
        REQUIRE(check.result() == ImageHealth::GOOD);
    }
    SECTION("a covered lens") {
        for(unsigned i = 0; i < 3; ++i) check.add(makeFrame(type, 0, 0, 1.0, i));
        REQUIRE(check.result() == ImageHealth::BLACK);
    }
    SECTION("a saturated image") {
        for(unsigned i = 0; i < 3; ++i) check.add(makeFrame(type, 255, 0, 0.0, i));
        REQUIRE(check.result() == ImageHealth::BLANK);
    }
    SECTION("the same image again and again") {
        for(unsigned i = 0; i < 3; ++i) check.add(makeFrame(type, 40, 100, 1.5, 7));
        REQUIRE(check.result() == ImageHealth::FROZEN);
    }
    SECTION("auto exposure that starts dark") {
        check.add(makeFrame(type, 0, 0, 0.0, 1));
        check.add(makeFrame(type, 40, 100, 1.5, 2));
        REQUIRE(check.result() == ImageHealth::GOOD);
    }
    SECTION("a dark wall with visible shading") {
        for(unsigned i = 0; i < 2; ++i) check.add(makeFrame(type, 20, 12, 1.5, i));
        REQUIRE(check.result() == ImageHealth::GOOD);
    }
}

TEST_CASE("Image health does not judge depth frames or broken buffers") {
    ImageHealthCheck check;
    dai::ImgFrame depth;
    depth.setType(dai::ImgFrame::Type::RAW16);
    depth.setSize(WIDTH, HEIGHT);
    depth.setData(std::vector<std::uint8_t>(std::size_t{WIDTH} * HEIGHT * 2));
    check.add(depth);

    dai::ImgFrame truncated;
    truncated.setType(dai::ImgFrame::Type::GRAY8);
    truncated.setSize(WIDTH, HEIGHT);
    truncated.setData(std::vector<std::uint8_t>(WIDTH));
    check.add(truncated);
    REQUIRE(check.result() == ImageHealth::UNKNOWN);
}

TEST_CASE("IMU health finds stuck readings and wrong gravity") {
    const auto good = dai::utility::checkImuHealth(makePackets(9.81f, 0.02f));
    CHECK_FALSE(good.accelerometerStuck);
    CHECK_FALSE(good.gyroscopeStuck);
    CHECK(good.isGravityPlausible());

    const auto stuck = dai::utility::checkImuHealth(makePackets(9.81f, 0.0f));
    CHECK(stuck.accelerometerStuck);
    CHECK(stuck.gyroscopeStuck);

    CHECK_FALSE(dai::utility::checkImuHealth(makePackets(4.9f, 0.02f)).isGravityPlausible());
    CHECK_FALSE(dai::utility::checkImuHealth({}).isGravityPlausible());
}
