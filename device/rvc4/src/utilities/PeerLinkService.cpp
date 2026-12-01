#include "PeerLinkService.hpp"

#include <arpa/inet.h>
#include <ifaddrs.h>
#include <net/if.h>
#include <netinet/in.h>
#include <spdlog/logger.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <stdexcept>
#include <thread>

#include "OSUtils.hpp"
#include "peerlink/PeerLinkClient.hpp"
#include "peerlink/PeerLinkProtocol.hpp"
#include "utility/Logging.hpp"

namespace dai {
namespace gate {

namespace {

constexpr const char* PEER_LINK_PORT_ENV = "DEPTHAI_PEER_LINK_PORT";
constexpr int BIND_ATTEMPTS = 20;
constexpr std::chrono::milliseconds BIND_RETRY_INTERVAL{100};
// After a failed start, callers fail fast for this long
constexpr std::chrono::seconds BIND_FAILURE_HOLD{2};
constexpr std::uint32_t MIN_PROBE_TIMEOUT_MS = 50;
constexpr std::uint32_t MAX_PROBE_TIMEOUT_MS = 1000;

std::uint16_t peerLinkPort(spdlog::logger& logger) {
    const char* value = std::getenv(PEER_LINK_PORT_ENV);
    if(value == nullptr || *value == '\0') return peerlink::PEERLINK_DEFAULT_PORT;
    try {
        const auto port = std::stoul(value);
        if(port > 0 && port <= 65535) return static_cast<std::uint16_t>(port);
    } catch(const std::exception&) {
    }
    logger.warn("{}='{}' is not a valid port, using {}", PEER_LINK_PORT_ENV, value, peerlink::PEERLINK_DEFAULT_PORT);
    return peerlink::PEERLINK_DEFAULT_PORT;
}

bool isPeerLinkInterface(const std::string& name) {
    // USB gadget networking, and container bridges that have the same address on every device
    for(const char* prefix : {"usb", "rndis", "docker", "veth", "br-"}) {
        if(name.rfind(prefix, 0) == 0) return false;
    }
    return true;
}

}  // namespace

PeerLinkService& PeerLinkService::getInstance() {
    // Never destroyed: the process exits with the listener threads still running, and the loggers they use
    // may be gone by the time static destructors run. The OS closes the sockets.
    static auto* instance = new PeerLinkService();
    return *instance;
}

void PeerLinkService::configure(const std::string& id, std::shared_ptr<spdlog::logger> log) {
    std::lock_guard<std::mutex> lock(mutex);
    listenerId = id;
    logger = std::move(log);
}

std::shared_ptr<peerlink::PeerLinkListener> PeerLinkService::getListener(bool waitForPort) {
    std::lock_guard<std::mutex> lock(mutex);
    if(listener) return listener;
    if(!lastStartError.empty() && std::chrono::steady_clock::now() - lastStartFailure < BIND_FAILURE_HOLD) {
        throw std::runtime_error(lastStartError);
    }
    auto& log = logger ? *logger : Logging::getInstance().logger;
    peerlink::PeerLinkListener::Config config;
    config.port = peerLinkPort(log);
    config.listenerId = listenerId.empty() ? getSerialNumber() : listenerId;
    config.logger = logger;
    auto candidate = std::make_shared<peerlink::PeerLinkListener>(config);
    for(int attempt = 1;; attempt++) {
        try {
            candidate->start();
            listener = std::move(candidate);
            return listener;
        } catch(const std::exception& ex) {
            if(!waitForPort) throw;
            // A previous session may still be exiting and hold the port
            if(attempt >= BIND_ATTEMPTS) {
                log.warn("Direct device links are not available: {}", ex.what());
                lastStartFailure = std::chrono::steady_clock::now();
                lastStartError = ex.what();
                throw;
            }
        }
        std::this_thread::sleep_for(BIND_RETRY_INTERVAL);
    }
}

nlohmann::json PeerLinkService::getPeerLinkInfo() {
    const auto current = getListener();
    peerlink::PeerLinkInfo info;
    info.protocolVersion = peerlink::PEERLINK_PROTOCOL_VERSION;
    info.port = current->getPort();
    info.addresses = getPeerLinkAddresses();
    info.listenerId = current->getListenerId();
    return peerlink::toJson(info);
}

std::string PeerLinkService::probePeer(const std::string& host, std::uint16_t port, std::uint32_t timeoutMs) const {
    // The probe fits in its timeout and accepts only numeric addresses, so the RPC thread is held for at most
    // MAX_PROBE_TIMEOUT_MS; the host waits a little longer than the timeout it asks for
    const auto timeout = std::chrono::milliseconds(std::clamp(timeoutMs, MIN_PROBE_TIMEOUT_MS, MAX_PROBE_TIMEOUT_MS));
    return peerlink::probe(host, port, timeout).value_or("");
}

void PeerLinkService::registerReceiver(const std::string& streamName, const std::shared_ptr<peerlink::PeerLinkReceiver>& receiver) {
    std::lock_guard<std::mutex> lock(receiversMutex);
    receivers[streamName] = receiver;
    // Endpoints the host sent before this PeerLinkIn started are newer than the ones in its properties
    const auto pending = pendingEndpoints.find(streamName);
    if(pending != pendingEndpoints.end()) {
        receiver->setEndpoints(pending->second);
        pendingEndpoints.erase(pending);
    }
}

void PeerLinkService::unregisterReceiver(const std::string& streamName, const std::shared_ptr<peerlink::PeerLinkReceiver>& receiver) {
    std::lock_guard<std::mutex> lock(receiversMutex);
    const auto it = receivers.find(streamName);
    if(it != receivers.end() && it->second.lock() == receiver) {
        receivers.erase(it);
    }
}

void PeerLinkService::setPeerLinkEndpoints(const std::string& streamName, const std::vector<std::string>& endpoints) {
    std::shared_ptr<peerlink::PeerLinkReceiver> receiver;
    {
        std::lock_guard<std::mutex> lock(receiversMutex);
        const auto it = receivers.find(streamName);
        if(it != receivers.end()) receiver = it->second.lock();
        if(receiver == nullptr) {
            // The pipeline was just sent and its PeerLinkIn has not started yet: it takes them when it registers
            pendingEndpoints[streamName] = endpoints;
            return;
        }
    }
    receiver->setEndpoints(endpoints);
}

std::vector<std::string> getPeerLinkAddresses() {
    std::vector<std::string> addresses;
    ifaddrs* interfaces = nullptr;
    if(getifaddrs(&interfaces) != 0) return addresses;
    const std::unique_ptr<ifaddrs, decltype(&freeifaddrs)> guard(interfaces, freeifaddrs);
    for(auto* iface = interfaces; iface != nullptr; iface = iface->ifa_next) {
        if(iface->ifa_addr == nullptr || iface->ifa_addr->sa_family != AF_INET) continue;
        const auto flags = iface->ifa_flags;
        if((flags & IFF_LOOPBACK) != 0 || (flags & IFF_UP) == 0 || (flags & IFF_RUNNING) == 0) continue;
        if(iface->ifa_name == nullptr || !isPeerLinkInterface(iface->ifa_name)) continue;
        std::array<char, INET_ADDRSTRLEN> ip{};
        const auto* address = reinterpret_cast<const sockaddr_in*>(iface->ifa_addr);
        if(inet_ntop(AF_INET, &address->sin_addr, ip.data(), ip.size()) == nullptr) continue;
        if(std::find(addresses.begin(), addresses.end(), ip.data()) == addresses.end()) {
            addresses.emplace_back(ip.data());
        }
    }
    return addresses;
}

}  // namespace gate
}  // namespace dai
