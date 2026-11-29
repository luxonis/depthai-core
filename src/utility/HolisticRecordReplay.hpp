#pragma once

#include <filesystem>
#include <string>

#include "depthai/pipeline/Pipeline.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "depthai/pipeline/node/host/Record.hpp"
    #include "depthai/pipeline/node/host/Replay.hpp"
#endif

namespace dai {
namespace utility {

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
bool mockCameraFeatures(DeviceBase& device, std::filesystem::path replayPath);
bool setupHolisticRecord(Pipeline pipeline,
                         const std::string& deviceId,
                         RecordConfig& recordConfig,
                         std::unordered_map<std::string, std::filesystem::path>& outFilenames,
                         bool legacy = false);
bool setupHolisticReplay(Pipeline pipeline,
                         std::filesystem::path replayPath,
                         const std::string& deviceId,
                         RecordConfig& recordConfig,
                         std::unordered_map<std::string, std::filesystem::path>& outFilenames,
                         bool legacy = false,
                         std::optional<HolisticReplayOnEnd> onEnd = std::nullopt);
#endif

}  // namespace utility
}  // namespace dai
