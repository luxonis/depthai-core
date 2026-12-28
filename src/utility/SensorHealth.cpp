#include "utility/SensorHealth.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <utility>

#include "depthai/device/DeviceBase.hpp"
#include "spdlog/fmt/fmt.h"

namespace dai {
namespace utility {

namespace {

constexpr std::size_t SAMPLED_COLUMNS = 320;
constexpr double MIN_DETAIL_STDDEV = 2.0;
constexpr double BLACK_MEAN = 16.0;
constexpr std::size_t MIN_IMU_PACKETS = 20;
constexpr float MIN_GRAVITY = 8.3f;
constexpr float MAX_GRAVITY = 11.3f;

bool hasEightBitLuma(ImgFrame::Type type) {
    using Type = ImgFrame::Type;
    return type == Type::GRAY8 || type == Type::RAW8 || type == Type::NV12 || type == Type::NV21 || type == Type::YUV420p;
}

std::vector<std::uint8_t> sampleLuma(const ImgFrame& frame) {
    const auto data = frame.getData();
    const std::size_t width = frame.getWidth();
    const std::size_t height = frame.getHeight();
    const std::size_t stride = std::max<std::size_t>(frame.getStride(), width);
    const std::size_t offset = frame.fb.p1Offset;
    if(!hasEightBitLuma(frame.getType()) || width == 0 || height == 0 || data.size() < offset + stride * (height - 1) + width) return {};

    const std::size_t step = std::max<std::size_t>(1, width / SAMPLED_COLUMNS);
    std::vector<std::uint8_t> samples;
    samples.reserve((width / step + 1) * (height / step + 1));
    for(std::size_t y = 0; y < height; y += step) {
        for(std::size_t x = 0; x < width; x += step) {
            samples.push_back(data[offset + y * stride + x]);
        }
    }
    return samples;
}

template <typename Get>
bool isStuck(const std::vector<IMUPacket>& packets, Get get) {
    const auto& first = get(packets.front());
    return std::all_of(packets.begin(), packets.end(), [&](const IMUPacket& packet) {
        const auto& report = get(packet);
        return report.x == first.x && report.y == first.y && report.z == first.z;
    });
}

}  // namespace

void ImageHealthCheck::add(const ImgFrame& frame) {
    auto samples = sampleLuma(frame);
    if(samples.empty()) return;

    double sum = 0.0;
    double squares = 0.0;
    for(const double value : samples) {
        sum += value;
        squares += value * value;
    }
    const double count = static_cast<double>(samples.size());
    lastMean = sum / count;
    hasDetail = hasDetail || std::sqrt(std::max(0.0, squares / count - lastMean * lastMean)) >= MIN_DETAIL_STDDEV;
    hasChanged = hasChanged || (!previous.empty() && samples != previous);
    previous = std::move(samples);
}

ImageHealth ImageHealthCheck::result() const {
    if(previous.empty()) return ImageHealth::UNKNOWN;
    if(!hasDetail) return lastMean < BLACK_MEAN ? ImageHealth::BLACK : ImageHealth::BLANK;
    return hasChanged ? ImageHealth::GOOD : ImageHealth::FROZEN;
}

std::string describeImageProblem(CameraBoardSocket socket, ImageHealth health) {
    const std::string camera = "The image of camera " + toString(socket);
    switch(health) {
        case ImageHealth::BLACK:
            return camera + " is black. Remove what covers the lens, or point the camera at a lit scene. If it stays black, the sensor can be broken.";
        case ImageHealth::BLANK:
            return camera + " has no detail. Remove what covers the lens, or point the camera at a scene with some detail.";
        case ImageHealth::FROZEN:
            return camera + " does not change. Restart the device; if it happens again, the sensor or its connection can be broken.";
        case ImageHealth::UNKNOWN:
        case ImageHealth::GOOD:
        default:
            return "";
    }
}

bool ImuHealth::isGravityPlausible() const {
    return acceleration >= MIN_GRAVITY && acceleration <= MAX_GRAVITY;
}

ImuHealth checkImuHealth(const std::vector<IMUPacket>& packets) {
    ImuHealth health;
    if(packets.empty()) return health;

    std::vector<float> magnitudes;
    magnitudes.reserve(packets.size());
    for(const auto& packet : packets) {
        const auto& a = packet.acceleroMeter;
        magnitudes.push_back(std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z));
    }
    const auto middle = magnitudes.begin() + static_cast<std::ptrdiff_t>(magnitudes.size() / 2);
    std::nth_element(magnitudes.begin(), middle, magnitudes.end());
    health.acceleration = *middle;

    if(packets.size() >= MIN_IMU_PACKETS) {
        health.accelerometerStuck = isStuck(packets, [](const IMUPacket& packet) -> const IMUReportAccelerometer& { return packet.acceleroMeter; });
        health.gyroscopeStuck = isStuck(packets, [](const IMUPacket& packet) -> const IMUReportGyroscope& { return packet.gyroscope; });
    }
    return health;
}

std::string describeStuckImu(bool accelerometer) {
    return std::string("The ") + (accelerometer ? "accelerometer" : "gyroscope")
           + " always reports the same value. Restart the device; if it happens again, the IMU can be broken.";
}

float getHottestChipTemperature(DeviceBase& device) {
    const auto chip = device.getChipTemperature();
    const float hottest = std::max({chip.css, chip.mss, chip.upa, chip.dss});
    if(hottest <= 0.0f) throw std::runtime_error("no temperature sensor could be read");
    return hottest;
}

std::string describeHotChip(float temperature) {
    return fmt::format("The chip is at {:.0f} degrees Celsius. Improve the airflow or mount the device on metal, or it will slow down or shut down.",
                       temperature);
}

}  // namespace utility
}  // namespace dai
