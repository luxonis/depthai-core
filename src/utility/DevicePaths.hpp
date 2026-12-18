#pragma once

#include <string>

namespace dai {
namespace devicepaths {

inline constexpr const char* kRecordings = "/data/depthai/recordings";
inline constexpr const char* kReplayCache = "/data/depthai/replay_cache";

inline bool isAbsolute(const std::string& path) {
    return !path.empty() && path.front() == '/';
}

inline std::string join(const std::string& directory, const std::string& name) {
    if(directory.empty() || directory.back() == '/') return directory + name;
    return directory + '/' + name;
}

}  // namespace devicepaths
}  // namespace dai
