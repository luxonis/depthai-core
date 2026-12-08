#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <optional>
#include <thread>

#include "depthai/depthai.hpp"
#include "utility/Environment.hpp"

namespace {
class ScopedReconnectTimeout {
   public:
    ScopedReconnectTimeout() {
        if(const auto* value = std::getenv("DEPTHAI_RECONNECT_TIMEOUT")) previous = value;
        dai::utility::setEnv("DEPTHAI_RECONNECT_TIMEOUT", "45000");
    }

    ~ScopedReconnectTimeout() {
        if(previous) {
            dai::utility::setEnv("DEPTHAI_RECONNECT_TIMEOUT", *previous);
        } else {
            dai::utility::unsetEnv("DEPTHAI_RECONNECT_TIMEOUT");
        }
    }

   private:
    std::optional<std::string> previous;
};
}  // namespace

TEST_CASE("Device OS version is cached at connection and survives close", "[DeviceOSVersion]") {
    dai::Device device;
    const auto version = device.getOSVersion();
    REQUIRE(version.empty() == (device.getPlatform() != dai::Platform::RVC4));
    REQUIRE(device.getOSVersion() == version);
    device.close();
    REQUIRE(device.getOSVersion() == version);
}

TEST_CASE("Device OS version is available after reconnect", "[DeviceOSVersion][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    std::atomic<bool> reconnected{false};
    dai::Device device;
    if(device.getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    if(!std::get<0>(dai::XLinkConnection::getDeviceById(device.getDeviceId(), X_LINK_ANY_STATE, false))) {
        SKIP("Reconnect requires device discovery by ID");
    }
    const auto expected = device.getOSVersion();
    device.setMaxReconnectionAttempts(3, [&](dai::DeviceBase::ReconnectionStatus status) {
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTED) reconnected = true;
    });
    device.getConnection()->close();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
    while(!reconnected && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    REQUIRE(reconnected.load());
    REQUIRE(device.getOSVersion() == expected);
}
