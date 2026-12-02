#include "PeerLinkIn.hpp"

// std
#include <algorithm>
#include <chrono>
#include <functional>

// project
#include <depthai/pipeline/datatype/MessageGroup.hpp>

#include "utilities/FrameAlignment.hpp"
#include "utilities/PeerLinkService.hpp"

namespace dai {
namespace gate {

namespace {

// Unregisters the receiver on any exit of run()
struct UnregisterReceiverOnExit {
    std::function<void()> unregister;
    UnregisterReceiverOnExit(const UnregisterReceiverOnExit&) = delete;
    UnregisterReceiverOnExit& operator=(const UnregisterReceiverOnExit&) = delete;
    UnregisterReceiverOnExit(UnregisterReceiverOnExit&&) = delete;
    UnregisterReceiverOnExit& operator=(UnregisterReceiverOnExit&&) = delete;
    ~UnregisterReceiverOnExit() {
        unregister();
    }
};

// Converts frames and the frames inside a group, at any depth
std::shared_ptr<ADatatype> convertForDevice(std::shared_ptr<ADatatype> message) {
    if(auto group = std::dynamic_pointer_cast<MessageGroup>(message)) {
        for(auto& part : group->group) {
            part.second = convertForDevice(part.second);
        }
        return group;
    }
    return FrameAlignment::convertMessage(std::move(message));
}

}  // namespace

void PeerLinkIn::run() {
    using namespace std::chrono;
    std::string endpoints;
    for(const auto& endpoint : properties.producerEndpoints) {
        endpoints += (endpoints.empty() ? "" : ", ") + endpoint;
    }
    logger->info("{} running on device, stream '{}' from {}", getName(), properties.streamName, endpoints);

    auto& service = PeerLinkService::getInstance();
    peerlink::PeerLinkReceiver::Config config;
    config.client.endpoints = properties.producerEndpoints;
    config.client.streamName = properties.streamName;
    config.client.token = properties.token;
    // Skips an endpoint where another device answers, the producer may answer at its next address
    config.client.listenerId = properties.producerListenerId;
    // For the producer's log
    config.client.consumerId = service.getDeviceId();
    config.maxRetryInterval = milliseconds(std::max<std::uint32_t>(properties.reconnectIntervalMs, 100));
    config.logger = logger;
    auto current = std::make_shared<peerlink::PeerLinkReceiver>(config);
    {
        std::lock_guard<std::mutex> lock(receiverMutex);
        receiver = current;
        if(stopping) current->stop();
    }
    // The host points the receiver at the producer's new addresses when the producer reconnects elsewhere
    service.registerReceiver(properties.streamName, current);
    const UnregisterReceiverOnExit unregisterOnExit{[&]() { service.unregisterReceiver(properties.streamName, current); }};

    while(mainLoop()) {
        // Reconnects by itself while the producing device is away; returns nullptr only once stopped
        std::shared_ptr<ADatatype> message;
        {
            auto blockEvent = this->inputBlockEvent();
            message = current->receive();
        }
        if(message == nullptr) break;
        message = convertForDevice(std::move(message));
        auto blockEvent = this->outputBlockEvent();
        out.send(message);
    }
}

void PeerLinkIn::onStop() {
    std::lock_guard<std::mutex> lock(receiverMutex);
    stopping = true;
    if(receiver != nullptr) receiver->stop();
}

}  // namespace gate
}  // namespace dai
