#pragma once

// std
#include <memory>
#include <mutex>

// libraries
#include "depthai/pipeline/node/internal/PeerLinkOut.hpp"

// shared
#include "peerlink/PeerLinkListener.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace gate {

/// Producing end of a direct device-to-device link: sends its input to the consumer device connected to the peer-link listener
class PeerLinkOut : public node::internal::PeerLinkOut {
   public:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    constexpr static const char* NAME = node::internal::PeerLinkOut::NAME;

   public:
    PeerLinkOut() : PeerLinkOut(std::make_unique<PeerLinkOut::Properties>()) {}
    PeerLinkOut(std::unique_ptr<Properties> props) : node::internal::PeerLinkOut(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }

    void run() override;
    void onStop() override;

   private:
    // Unregisters the stream; a send in progress returns at once
    void unregister();

    std::mutex streamMutex;
    std::shared_ptr<peerlink::PeerLinkListener> listener;
    std::shared_ptr<peerlink::PeerLinkStream> stream;
    bool stopping = false;
};

}  // namespace gate
}  // namespace dai
