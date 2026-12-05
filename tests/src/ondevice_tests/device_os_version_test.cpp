#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <functional>
#include <stdexcept>
#include <thread>

#include "depthai/depthai.hpp"
namespace dai::detail {
std::optional<Version> parseDeviceOSVersion(std::string version);
}

namespace dai {
struct DeviceOSVersionTestAccess {
    static void set(DeviceBase& device, std::string version) {
        device.setCachedOSVersion(std::move(version));
    }

    static void setReader(DeviceBase& device, std::function<std::string()> reader) {
        device.setOSVersionReaderForTest(std::move(reader));
    }
};
}  // namespace dai

TEST_CASE("Device OS version cache replaces and clears previous metadata", "[DeviceOSVersion]") {
    dai::Device device;
    dai::DeviceOSVersionTestAccess::set(device, "1.45.0");
    REQUIRE(device.getCachedOSVersion() == dai::Version(1, 45, 0));
    dai::DeviceOSVersionTestAccess::set(device, "r2-1.47.0");
    REQUIRE(device.getCachedOSVersion() == dai::Version(1, 47, 0));
    SECTION("Unrecognized metadata clears the previous version") {
        dai::DeviceOSVersionTestAccess::set(device, "invalid");
    }
    SECTION("Unavailable metadata clears the previous version") {
        dai::DeviceOSVersionTestAccess::set(device, "");
    }
    REQUIRE_FALSE(device.getCachedOSVersion());
    device.close();
    REQUIRE_FALSE(device.getCachedOSVersion());
}

TEST_CASE("Device OS version is cached and survives close", "[DeviceOSVersion]") {
    dai::Device device;
    const auto cached = device.getCachedOSVersion();
    if(device.getPlatform() == dai::Platform::RVC4) {
        REQUIRE(cached == dai::detail::parseDeviceOSVersion(device.getOSVersion()));
    } else {
        REQUIRE_FALSE(cached);
    }
    device.close();
    REQUIRE(device.getCachedOSVersion() == cached);
}

TEST_CASE("Device OS version is refreshed after reconnect", "[DeviceOSVersion][Reconnect]") {
    std::atomic<bool> reconnected{false};
    std::atomic<bool> injectedReadCalled{false};
    std::function<std::string()> reader;
    dai::Device device;
    if(device.getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    if(!std::get<0>(dai::XLinkConnection::getDeviceById(device.getDeviceId(), X_LINK_ANY_STATE, false))) {
        SKIP("Reconnect requires device discovery by ID");
    }
    const auto expected = dai::detail::parseDeviceOSVersion(device.getOSVersion());
    const auto stale = expected == dai::Version(0, 0, 0) ? "0.0.1" : "0.0.0";
    dai::DeviceOSVersionTestAccess::set(device, stale);
    REQUIRE(device.getCachedOSVersion() == dai::Version(stale));
    SECTION("Successful metadata read replaces the stale version") {}
    SECTION("Malformed metadata clears the stale version") {
        reader = [] { return "invalid"; };
    }
    SECTION("Failed metadata read clears the stale version") {
        reader = []() -> std::string { throw std::runtime_error("OS version RPC failed"); };
    }
    device.setMaxReconnectionAttempts(3, [&](dai::DeviceBase::ReconnectionStatus status) {
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTING && reader) {
            // Install the reader on the monitor thread, before it calls init2.
            dai::DeviceOSVersionTestAccess::setReader(device, [&] {
                injectedReadCalled = true;
                return reader();
            });
        }
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTED) reconnected = true;
    });
    device.getConnection()->close();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
    while(!reconnected && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    REQUIRE(reconnected.load());
    REQUIRE(device.getCachedOSVersion() != dai::Version(stale));
    if(reader) {
        REQUIRE(injectedReadCalled.load());
        REQUIRE_FALSE(device.getCachedOSVersion());
    } else {
        REQUIRE(device.getCachedOSVersion() == dai::detail::parseDeviceOSVersion(device.getOSVersion()));
    }
}
