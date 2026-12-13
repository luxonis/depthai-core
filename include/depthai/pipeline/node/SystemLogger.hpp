#pragma once

#include <depthai/pipeline/DeviceNode.hpp>

// shared
#include <depthai/properties/SystemLoggerProperties.hpp>

namespace dai {
namespace node {

/**
 * @brief SystemLogger node. Send system information periodically.
 */
class SystemLogger : public DeviceNodeCRTP<DeviceNode, SystemLogger, SystemLoggerProperties> {
   public:
    constexpr static const char* NAME = "SystemLogger";
    using DeviceNodeCRTP::DeviceNodeCRTP;

    /**
     * Reports memory usage, CPU load and temperatures. RVC2 emits SystemInformation.
     * RVC4 and RVC2NG emit SystemInformationRVC4.
     *
     * On RVC2NG, DDR values are Linux memory in bytes and process memory is RSS in KiB.
     * CPU loads are fractions of capacity over the reported interval. Loads without
     * a usable tick delta are NaN.
     *
     * RVC2NG reports one chip temperature in degrees Celsius in chipTemperature.average.
     * The subsystem fields are NaN on RVC2NG, as is the average if the sensor is unavailable.
     */
    Output out{*this, {"out", DEFAULT_GROUP, {{{DatatypeEnum::SystemInformation, false}, {DatatypeEnum::SystemInformationRVC4, false}}}}};

    /**
     * Set the rate at which the node sends messages.
     * On RVC2NG, the sampling period must be between 1 and 2147483647 milliseconds.
     * @param hz Sending rate in hertz (messages per second)
     */
    void setRate(float hz);

    /**
     * Gets logging rate, at which messages will be sent out
     */
    float getRate();

    void buildInternal() override;
};

}  // namespace node
}  // namespace dai
