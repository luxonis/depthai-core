#pragma once

#include "depthai/beta/properties/SCRFDParserProperties.hpp"
#include "depthai/pipeline/node/SCRFDParser.hpp"

namespace dai {
namespace beta {
namespace node {

using SCRFDParser [[deprecated("dai::beta::node::SCRFDParser moved to dai::node::SCRFDParser")]] = dai::node::SCRFDParser;

}  // namespace node
}  // namespace beta
}  // namespace dai
