#pragma once

namespace dai {
namespace devicepaths {

// Folders on the RVC4 device. The firmware and a host program that runs on the device (standalone) use the same ones.
inline constexpr const char* kRecordings = "/data/depthai/recordings";
inline constexpr const char* kReplayCache = "/data/depthai/replay_cache";

}  // namespace devicepaths
}  // namespace dai
