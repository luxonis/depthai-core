#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utility/LensHealth.hpp"

namespace dai {

class DeviceBase;

namespace utility {

constexpr float MAX_CHIP_TEMPERATURE_CELSIUS = 95.0f;  // RVC2 firmware shuts down above 105, RVC4 slows down from 108

enum class ImageHealth : std::uint8_t { UNKNOWN, GOOD, BLACK, BLANK, FROZEN };

class ImageHealthCheck {
   public:
    void add(const ImgFrame& frame);
    ImageHealth result() const;

   private:
    std::vector<std::uint8_t> previous;
    bool hasDetail = false;
    bool hasChanged = false;
    double lastMean = 0.0;
};

std::string describeImageProblem(CameraBoardSocket socket, ImageHealth health);

/// Luma of an 8-bit gray, YUV or RGB frame, halved in size when wider than 1920. False for other formats, such as encoded frames
bool copyLuma(const ImgFrame& frame, std::vector<std::uint8_t>& luma, std::size_t& width, std::size_t& height);
std::string describeLensHealth(CameraBoardSocket socket, LensHealth health);
std::string describeUnreadableImage(CameraBoardSocket socket);

struct ImuHealth {
    bool accelerometerStuck = false;
    bool gyroscopeStuck = false;
    float acceleration = 0.0f;  // Median magnitude in m/s^2
    bool isGravityPlausible() const;
};

ImuHealth checkImuHealth(const std::vector<IMUPacket>& packets);
std::string describeStuckImu(bool accelerometer);

float getHottestChipTemperature(DeviceBase& device);
std::string describeHotChip(float temperature);

}  // namespace utility
}  // namespace dai
