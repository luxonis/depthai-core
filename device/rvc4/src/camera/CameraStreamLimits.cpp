#include "CameraStreamLimits.hpp"

#include <fmt/format.h>

#include <algorithm>

namespace dai {

namespace {

bool isWide(const CameraStreamRequest& stream) {
    return stream.width > kMaxSingleIfeWidth;
}

}  // namespace

std::optional<std::string> checkWideStreams(const std::string& socketName, const std::vector<CameraStreamRequest>& streams) {
    const auto wideRaw = std::find_if(streams.begin(), streams.end(), [](const CameraStreamRequest& s) { return s.raw && isWide(s); });
    if(wideRaw != streams.end()) {
        return fmt::format(
            "Camera {}: RVC4 cannot give the raw output of the {}x{} sensor mode, because the raw path processes at most {} pixels in width. "
            "Use a smaller sensor resolution for the raw output (for example 4000x3000), or use the processed outputs only.",
            socketName,
            wideRaw->width,
            wideRaw->height,
            kMaxSingleIfeWidth);
    }
    const auto wide = std::find_if(streams.begin(), streams.end(), isWide);
    if(wide == streams.end() || streams.size() < 2) {
        return std::nullopt;
    }
    std::string list;
    for(const auto& stream : streams) {
        list += fmt::format("{}{}x{}{}", list.empty() ? "" : ", ", stream.width, stream.height, stream.raw ? " (raw)" : "");
    }
    return fmt::format(
        "Camera {}: the {}x{} output must be the only output of the camera on RVC4, but the camera has {} streams ({}). "
        "Request only the full resolution output and make the smaller images from it with an ImageManip node, or use outputs of at most {} "
        "pixels in width (for example 4000x3000).",
        socketName,
        wide->width,
        wide->height,
        streams.size(),
        list,
        kMaxSingleIfeWidth);
}

}  // namespace dai
