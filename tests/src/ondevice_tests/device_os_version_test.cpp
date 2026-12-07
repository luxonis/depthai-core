#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <optional>
#include <stdexcept>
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

namespace dai {
struct DeviceOSVersionTestAccess {
    static void refresh(DeviceBase& device) {
        device.refreshOSVersion();
    }

    static void setReader(DeviceBase& device, std::function<std::string()> reader) {
        device.setOSVersionReaderForTest(std::move(reader));
    }
};
}  // namespace dai

TEST_CASE("Device OS version preserves successful responses without reading again", "[DeviceOSVersion]") {
    unsigned reads = 0;
    std::string response;
    dai::Device device;
    if(device.getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    dai::DeviceOSVersionTestAccess::setReader(device, [&] {
        ++reads;
        return response;
    });
    for(const auto* version : {"1.45.0", "r2-1.47.0", "invalid", ""}) {
        response = version;
        dai::DeviceOSVersionTestAccess::refresh(device);
        const auto readsAfterRefresh = reads;
        REQUIRE(device.getOSVersion() == response);
        REQUIRE(device.getOSVersion() == response);
        REQUIRE(reads == readsAfterRefresh);
    }
    device.close();
    REQUIRE(device.getOSVersion() == response);
    REQUIRE(reads == 4);
}

TEST_CASE("Device OS version retries failed reads and caches the result", "[DeviceOSVersion]") {
    unsigned reads = 0;
    bool fail = true;
    dai::Device device;
    if(device.getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    dai::DeviceOSVersionTestAccess::setReader(device, [&]() -> std::string {
        ++reads;
        if(fail) throw std::runtime_error("OS version RPC failed");
        return "r2-1.47.0";
    });
    REQUIRE_THROWS_WITH(dai::DeviceOSVersionTestAccess::refresh(device), "OS version RPC failed");
    REQUIRE(reads == 1);
    REQUIRE_THROWS_WITH(device.getOSVersion(), "OS version RPC failed");
    REQUIRE(reads == 2);
    fail = false;
    REQUIRE(device.getOSVersion() == "r2-1.47.0");
    REQUIRE(reads == 3);
    REQUIRE(device.getOSVersion() == "r2-1.47.0");
    REQUIRE(reads == 3);
}

TEST_CASE("Device OS version is cached at connection and survives close", "[DeviceOSVersion]") {
    dai::Device device;
    const auto cached = device.getOSVersion();
    dai::DeviceOSVersionTestAccess::setReader(device, []() -> std::string { throw std::runtime_error("Unexpected OS version read"); });
    REQUIRE(device.getOSVersion() == cached);
    if(device.getPlatform() != dai::Platform::RVC4) {
        REQUIRE(cached.empty());
        REQUIRE_NOTHROW(dai::DeviceOSVersionTestAccess::refresh(device));
        REQUIRE(device.getOSVersion().empty());
    }
    device.close();
    REQUIRE(device.getOSVersion() == cached);
}

TEST_CASE("Device OS version is refreshed after reconnect", "[DeviceOSVersion][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    std::atomic<bool> reconnected{false};
    std::atomic<unsigned> injectedReads{0};
    std::function<std::string()> reader;
    dai::Device device;
    if(device.getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    if(!std::get<0>(dai::XLinkConnection::getDeviceById(device.getDeviceId(), X_LINK_ANY_STATE, false))) {
        SKIP("Reconnect requires device discovery by ID");
    }
    const auto expected = device.getOSVersion();
    const std::string stale = expected == "0.0.0" ? "0.0.1" : "0.0.0";
    dai::DeviceOSVersionTestAccess::setReader(device, [&] { return stale; });
    dai::DeviceOSVersionTestAccess::refresh(device);
    dai::DeviceOSVersionTestAccess::setReader(device, {});
    REQUIRE(device.getOSVersion() == stale);
    SECTION("Successful metadata read replaces the stale version") {}
    SECTION("Malformed metadata replaces the stale version without retry") {
        reader = [] { return "invalid"; };
    }
    SECTION("Failed metadata read clears the stale version and is retried") {
        reader = [&]() -> std::string {
            if(injectedReads == 1) throw std::runtime_error("OS version RPC failed");
            return expected;
        };
    }
    device.setMaxReconnectionAttempts(3, [&](dai::DeviceBase::ReconnectionStatus status) {
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTING && reader) {
            dai::DeviceOSVersionTestAccess::setReader(device, [&] {
                ++injectedReads;
                return reader();
            });
        }
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTED) reconnected = true;
    });
    device.getConnection()->close();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
    while(!reconnected && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    REQUIRE(reconnected.load());
    if(reader) REQUIRE(injectedReads.load() == 1);
    const auto refreshed = device.getOSVersion();
    REQUIRE(refreshed != stale);
    REQUIRE((refreshed == expected || refreshed == "invalid"));
    const auto readsAfterGet = injectedReads.load();
    REQUIRE(device.getOSVersion() == refreshed);
    REQUIRE(injectedReads.load() == readsAfterGet);
    if(reader) REQUIRE(readsAfterGet == (refreshed == "invalid" ? 1 : 2));
}
