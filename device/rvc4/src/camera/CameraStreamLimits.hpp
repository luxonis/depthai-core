#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace dai {

constexpr uint32_t kMaxSingleIfeWidth = 5760;

struct CameraStreamRequest {
    uint32_t width{0};
    uint32_t height{0};
    bool raw{false};
    uint32_t requestedWidth{0};
    uint32_t requestedHeight{0};
};

std::optional<std::string> checkWideStreams(const std::string& socketName, const std::vector<CameraStreamRequest>& streams);

}  // namespace dai
