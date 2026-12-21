#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace dai {

class DeviceBase;

class DeviceReplayCache {
   public:
    static std::tuple<bool, std::string, std::uint64_t> prepareFile(DeviceBase& device, const std::string& hash, std::uint64_t totalBytes);
    static std::tuple<bool, std::string, std::uint64_t> beginDirectory(DeviceBase& device,
                                                                       const std::string& hash,
                                                                       const std::map<std::string, std::uint64_t>& files);
    static void write(DeviceBase& device, const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);
    static void commit(DeviceBase& device, const std::string& hash);
    static void abort(DeviceBase& device, const std::string& hash);
    static void release(DeviceBase& device, const std::vector<std::string>& keys);
    static std::tuple<int, int, double> sourceSize(DeviceBase& device, const std::string& absolutePath);
};

}  // namespace dai
