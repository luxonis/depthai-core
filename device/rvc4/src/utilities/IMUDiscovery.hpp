#pragma once

#include <mutex>
#include <unordered_map>
#include <vector>

namespace dai {
namespace gate {

struct IMUDescription {
    std::string imuType = "NONE";
};

class IMUDiscovery {
    IMUDiscovery();
    ~IMUDiscovery() = default;

    mutable std::mutex mtx;
    IMUDescription imuDescription;

    std::vector<std::string> possibleIMUs = {"bno08x", "bmi270", "imu-discoverable", "accel", "gyro", "mag", "rotv", "game_rv"};

   public:
    static IMUDiscovery& getInstance();
    IMUDiscovery(IMUDiscovery const&) = delete;
    void operator=(IMUDiscovery const&) = delete;

    IMUDescription forceEnumerateIMU();
    IMUDescription getIMUDescription() const;
    void overrideConnectedIMU(const std::string& imu);
};

}  // namespace gate

}  // namespace dai
