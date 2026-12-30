#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "depthai/xlink/XLinkConnection.hpp"

namespace dai {

/**
 * USB generation reported by the device health check.
 */
enum class UsbGeneration : std::uint8_t { UNKNOWN, USB_1_0, USB_1_1, USB_2_0, USB_3_0, USB_3_1 };

/**
 * Health check result reported by the device health check.
 */
enum class HealthCheckResult : std::uint8_t { NOT_RUN, PASS, FAIL };

/**
 * Configures which device health-check steps should run.
 */
struct HealthCheckConfig {
    bool checkUsbGeneration;
    bool measureBandwidth;
    bool verifyCameraFunctionality;
    bool verifyCameraCalibration;
    bool verifyImuFunctionality;
    bool verifyImuCalibration;
    bool verifyPowerSupply;

    std::chrono::milliseconds powerSupplyCheckDuration;
    bool checkTemperature;

    explicit HealthCheckConfig(bool checkUsbGeneration = true,
                               bool measureBandwidth = true,
                               bool verifyCameraFunctionality = true,
                               bool verifyCameraCalibration = true,
                               bool verifyImuFunctionality = true,
                               bool verifyImuCalibration = true,
                               bool verifyPowerSupply = true,
                               std::chrono::milliseconds powerSupplyCheckDuration = std::chrono::seconds(20),
                               bool checkTemperature = true)
        : checkUsbGeneration(checkUsbGeneration),
          measureBandwidth(measureBandwidth),
          verifyCameraFunctionality(verifyCameraFunctionality),
          verifyCameraCalibration(verifyCameraCalibration),
          verifyImuFunctionality(verifyImuFunctionality),
          verifyImuCalibration(verifyImuCalibration),
          verifyPowerSupply(verifyPowerSupply),
          powerSupplyCheckDuration(powerSupplyCheckDuration),
          checkTemperature(checkTemperature) {}
};

/**
 * Health check issue type
 */
enum class HealthCheckIssueType : std::uint8_t {
    Warning,
    Error,
};

/**
 * Health check issue stage
 */
enum class HealthCheckIssueStage : std::uint8_t {
    Connection,
    DeviceAvailability,
    UsbGeneration,
    Bandwidth,
    CameraFunctionality,
    CameraCalibration,
    ImuFunctionality,
    ImuCalibration,
    PowerSupply,
    CameraImage,
    Temperature,
};

/**
 * Health check issue, which contains the details of the issue
 */
struct HealthCheckIssue {
    HealthCheckIssueType type;
    HealthCheckIssueStage stage;
    std::string message;

    HealthCheckIssue() = delete;
    HealthCheckIssue(HealthCheckIssueType type, HealthCheckIssueStage stage, std::string message) : type(type), stage(stage), message(std::move(message)) {}
};

/**
 * Device health-check results.
 */
struct HealthCheckMetrics {
    UsbGeneration usbGeneration = UsbGeneration::UNKNOWN;
    float bandwidthMbps = 0.0f;
    HealthCheckResult cameraFunctionality = HealthCheckResult::NOT_RUN;
    HealthCheckResult cameraCalibration = HealthCheckResult::NOT_RUN;
    HealthCheckResult imuFunctionality = HealthCheckResult::NOT_RUN;
    HealthCheckResult imuCalibration = HealthCheckResult::NOT_RUN;
    HealthCheckResult powerSupplyFunctionality = HealthCheckResult::NOT_RUN;

    bool deviceInUse = false;
    bool deviceInSetupMode = false;
    bool missingUdevRules = false;

    std::vector<HealthCheckIssue> issues;

    /**
     * FAIL when an image of a color or mono camera is black, has no detail or does not change. Part of verifyCameraFunctionality.
     * A covered lens, a dark room and a broken sensor can look the same. NOT_RUN when no camera has an image to check, such as a ToF camera.
     */
    HealthCheckResult cameraImage = HealthCheckResult::NOT_RUN;
    /**
     * FAIL when the chip is close to the temperature at which it slows down or shuts down.
     */
    HealthCheckResult temperature = HealthCheckResult::NOT_RUN;
    /**
     * Highest chip temperature in degrees Celsius, 0 when it was not measured.
     */
    float chipTemperatureCelsius = 0.0f;

    std::string toString() const;
};

class DeviceHealthCheck {
    friend class DeviceBase;

   public:
    DeviceHealthCheck() = delete;

   private:
    static HealthCheckMetrics run(const DeviceInfo& devInfo, const HealthCheckConfig& config, const std::function<bool()>& shouldStop = nullptr);
};

}  // namespace dai
