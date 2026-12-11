#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "depthai/depthai.hpp"
#include "utility/Environment.hpp"

namespace {
using Role = dai::ExternalFrameSyncRole;
using ReconnectionStatus = dai::DeviceBase::ReconnectionStatus;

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

std::shared_ptr<dai::Device> connectRvc4() {
    auto device = std::make_shared<dai::Device>();
    if(device->getPlatform() != dai::Platform::RVC4) SKIP("Requires RVC4");
    if(!std::get<0>(dai::XLinkConnection::getDeviceById(device->getDeviceId(), X_LINK_ANY_STATE, false))) {
        SKIP("Reconnect requires device discovery by ID");
    }
    return device;
}

Role autoDetectedRole(dai::Device& device) {
    REQUIRE(std::get<0>(device.setExternalFrameSyncRole(Role::AUTO_DETECT)));
    return device.getExternalFrameSyncRole();
}

// A role that AUTO_DETECT does not choose, so a reconnect that loses it reads back differently
Role setRoleOtherThan(dai::Device& device, Role autoRole) {
    const auto role = autoRole == Role::ISOLATED ? Role::MASTER : Role::ISOLATED;
    const auto [ok, error] = device.setExternalFrameSyncRole(role);
    if(!ok) SKIP("AUTO_DETECT gives ISOLATED and the device refuses MASTER: " << error);
    return role;
}

std::shared_ptr<dai::MessageQueue> startCamera(dai::Pipeline& pipeline) {
    auto* output = pipeline.create<dai::node::Camera>()->build()->requestOutput(std::make_pair(640, 400));
    REQUIRE(output != nullptr);
    auto queue = output->createOutputQueue();
    pipeline.start();
    bool timedOut = false;
    REQUIRE(queue->get<dai::ImgFrame>(std::chrono::duration<double>(15), timedOut) != nullptr);
    return queue;
}

void dropLinkAndWaitForReconnect(dai::Device& device) {
    auto status = std::make_shared<std::atomic<ReconnectionStatus>>(ReconnectionStatus::RECONNECTING);  // The callback outlives this call
    device.setMaxReconnectionAttempts(3, [status](ReconnectionStatus value) {
        if(value != ReconnectionStatus::RECONNECTING) *status = value;
    });
    device.getConnection()->close();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(90);
    while(*status == ReconnectionStatus::RECONNECTING && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    REQUIRE(status->load() == ReconnectionStatus::RECONNECTED);
}
}  // namespace

TEST_CASE("An explicit external frame sync role is kept after a reconnect", "[ExternalFrameSyncRole][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    auto device = connectRvc4();
    const auto role = setRoleOtherThan(*device, autoDetectedRole(*device));
    dai::Pipeline pipeline(device);
    auto queue = startCamera(pipeline);
    REQUIRE(device->getExternalFrameSyncRole() == role);

    dropLinkAndWaitForReconnect(*device);
    REQUIRE(device->isPipelineRunning());
    REQUIRE(device->getExternalFrameSyncRole() == role);
}

TEST_CASE("An explicit external frame sync role is kept after a reconnect with no pipeline", "[ExternalFrameSyncRole][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    auto device = connectRvc4();
    const auto role = setRoleOtherThan(*device, autoDetectedRole(*device));

    dropLinkAndWaitForReconnect(*device);
    REQUIRE(device->getExternalFrameSyncRole() == role);
}

TEST_CASE("Without a set role, a reconnect gives the same AUTO_DETECT role", "[ExternalFrameSyncRole][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    auto device = connectRvc4();
    dai::Pipeline pipeline(device);
    auto queue = startCamera(pipeline);
    const auto role = device->getExternalFrameSyncRole();

    dropLinkAndWaitForReconnect(*device);
    REQUIRE(device->isPipelineRunning());
    REQUIRE(device->getExternalFrameSyncRole() == role);
}

TEST_CASE("AUTO_DETECT clears the role that a reconnect sets again", "[ExternalFrameSyncRole][Reconnect]") {
    ScopedReconnectTimeout reconnectTimeout;
    auto device = connectRvc4();
    const auto autoRole = autoDetectedRole(*device);
    setRoleOtherThan(*device, autoRole);
    REQUIRE(std::get<0>(device->setExternalFrameSyncRole(Role::AUTO_DETECT)));
    dai::Pipeline pipeline(device);
    auto queue = startCamera(pipeline);

    dropLinkAndWaitForReconnect(*device);
    REQUIRE(device->isPipelineRunning());
    REQUIRE(device->getExternalFrameSyncRole() == autoRole);
}
