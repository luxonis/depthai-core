#pragma once

#include <nlohmann/json.hpp>
#include <string>

namespace dai {
namespace utility {

nlohmann::json imuFailureTelemetry(const std::string& nodeIdName, const std::string& message);

}  // namespace utility
}  // namespace dai
