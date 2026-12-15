#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {
namespace utility {
class BytePlayer;
}

namespace replay {

std::int32_t datatypeFromSchema(const std::string& schema);

std::shared_ptr<Buffer> nextRecordedBuffer(utility::BytePlayer& player, std::int32_t datatypeValue);

}  // namespace replay
}  // namespace dai
