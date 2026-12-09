#pragma once

#include <functional>
#include <optional>
#include <string>
#include <system_error>
#include <unordered_map>

#include "utilities/AuxConnector.hpp"
#include "utilities/GpioLine.hpp"

namespace dai {
namespace aux {

class ConnectorGpio {
   public:
    explicit ConnectorGpio(std::function<void(const std::string&)> warn);

    void setup(const std::string& name, gpio::Direction direction, Bias bias);

    bool release(const std::string& name);

    bool write(const std::string& name, int value);

    int read(const std::string& name);

   private:
    struct ConnectorLine {
        AcquiredLine acquired;
        Bias bias;
        std::optional<gpio::Line> line;  // Empty while a failed RELEASE leaves the pin ours, so that a later release can retry it
    };

    std::error_code releasePin(const AcquiredLine& acquired);

    [[noreturn]] void failSetup(const std::string& name, const std::string& setupError);

    void requestLine(const std::string& name, ConnectorLine& held, gpio::Direction direction);

    const gpio::Line* lineOf(const std::string& name) const;

    std::function<void(const std::string&)> warn;
    GpioPins pins;
    std::unordered_map<std::string, ConnectorLine> lines;  // Declared after pins, so the lines close before the connector file
};

}  // namespace aux
}  // namespace dai
