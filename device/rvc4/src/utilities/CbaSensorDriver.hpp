#pragma once

#include <optional>
#include <string_view>

namespace dai {
namespace gate {

std::optional<std::string_view> cbaSensorDriverForBoardConf(std::string_view boardConf);

}  // namespace gate
}  // namespace dai
