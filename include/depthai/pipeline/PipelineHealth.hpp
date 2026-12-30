#pragma once

#include <cstdint>
#include <string>

#include "depthai/common/CameraBoardSocket.hpp"

namespace dai {

enum class HealthStatus : std::uint8_t {
    /// Not checked yet, or it cannot be checked, see PartHealth::message
    UNKNOWN,
    GOOD,
    WARNING,
};

enum class HealthPart : std::uint8_t {
    CAMERA,
    IMU,
    TEMPERATURE,
};

/**
 * Health of one part of a device in a running pipeline, see Pipeline::getHealth()
 */
struct PartHealth {
    std::string deviceId;
    HealthPart part = HealthPart::CAMERA;
    /// Socket of the camera, AUTO for the other parts
    CameraBoardSocket socket = CameraBoardSocket::AUTO;
    HealthStatus status = HealthStatus::UNKNOWN;
    /// What is wrong and what to do about it, empty when the status is GOOD
    std::string message;
};

}  // namespace dai
