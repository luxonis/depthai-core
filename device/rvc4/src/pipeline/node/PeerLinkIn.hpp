#pragma once

// std
#include <memory>
#include <mutex>

// libraries
#include "depthai/pipeline/node/internal/PeerLinkIn.hpp"

// shared
#include "peerlink/PeerLinkClient.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace gate {

/// Consuming end of a direct device-to-device link: connects to the producing device and outputs what it receives
class PeerLinkIn : public node::internal::PeerLinkIn {
   public:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    constexpr static const char* NAME = node::internal::PeerLinkIn::NAME;

   public:
    PeerLinkIn() : PeerLinkIn(std::make_unique<PeerLinkIn::Properties>()) {}
    PeerLinkIn(std::unique_ptr<Properties> props) : node::internal::PeerLinkIn(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }

    void run() override;
    void onStop() override;

   private:
    std::mutex receiverMutex;
    std::shared_ptr<peerlink::PeerLinkReceiver> receiver;
    bool stopping = false;
};

}  // namespace gate
}  // namespace dai
