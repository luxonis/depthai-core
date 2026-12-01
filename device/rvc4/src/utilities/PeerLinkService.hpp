#pragma once

// Direct device-to-device links (peer links): the process-wide listener that PeerLinkOut nodes register their
// streams with and that other devices connect to, plus the RPC backends the host uses to plan the links.

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <vector>

#include "peerlink/PeerLinkClient.hpp"
#include "peerlink/PeerLinkListener.hpp"

namespace spdlog {
class logger;
}

namespace dai {
namespace gate {

class PeerLinkService {
   public:
    static PeerLinkService& getInstance();

    /// Sets the listener id and logger. Opens no port: the listener starts on first use, see getListener().
    void configure(const std::string& listenerId, std::shared_ptr<spdlog::logger> logger);

    /**
     * The listener, started on DEPTHAI_PEER_LINK_PORT (default 11494) on the first call, so a session without
     * cross-device links never opens the port. Retries for a short while when the port is still held by a
     * previous session, and again on the next call.
     * @param waitForPort False tries the port once, for a caller that retries by itself
     * @throws std::runtime_error when the listener cannot be started
     */
    std::shared_ptr<peerlink::PeerLinkListener> getListener(bool waitForPort = true);

    /// RPC getPeerLinkInfo; starts the listener. @throws std::runtime_error when it cannot be started
    nlohmann::json getPeerLinkInfo();

    /// RPC probePeer: listener id of the peer-link listener at host:port, empty when none answers or the host is not an IP address
    std::string probePeer(const std::string& host, std::uint16_t port, std::uint32_t timeoutMs) const;

    /// PeerLinkIn nodes register their receiver, so the host can point it at a producer that moved
    void registerReceiver(const std::string& streamName, const std::shared_ptr<peerlink::PeerLinkReceiver>& receiver);
    void unregisterReceiver(const std::string& streamName, const std::shared_ptr<peerlink::PeerLinkReceiver>& receiver);

    /// RPC setPeerLinkEndpoints: new producer endpoints for the PeerLinkIn of a stream. Kept for a PeerLinkIn that has not started yet.
    void setPeerLinkEndpoints(const std::string& streamName, const std::vector<std::string>& endpoints);

   private:
    PeerLinkService() = default;

    std::mutex mutex;
    std::string listenerId;
    std::shared_ptr<spdlog::logger> logger;
    std::shared_ptr<peerlink::PeerLinkListener> listener;
    // When the last start failed and why: callers within a short time fail fast instead of each retrying the bind
    std::chrono::steady_clock::time_point lastStartFailure;
    std::string lastStartError;

    std::mutex receiversMutex;
    std::unordered_map<std::string, std::weak_ptr<peerlink::PeerLinkReceiver>> receivers;
    // Endpoints for streams whose PeerLinkIn has not registered yet; guarded by receiversMutex
    std::unordered_map<std::string, std::vector<std::string>> pendingEndpoints;
};

/// IPv4 addresses of the network interfaces that can reach other devices (no loopback, USB gadget or container bridges)
std::vector<std::string> getPeerLinkAddresses();

}  // namespace gate
}  // namespace dai
