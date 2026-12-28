#pragma once

#include <cstdint>
#include <vector>

#include "depthai/utility/span.hpp"

namespace dai {
namespace utility {

enum class Profile { H264, H265 };
enum class SliceType { P, B, I, SP, SI, Unknown };

std::vector<SliceType> getTypesH264(span<const std::uint8_t> bs, bool breakOnFirst = false);  // Empty if the bitstream is malformed
std::vector<SliceType> getTypesH265(span<const std::uint8_t> bs, bool breakOnFirst = false);  // Empty if the bitstream is malformed

}  // namespace utility
}  // namespace dai
