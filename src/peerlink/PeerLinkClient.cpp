#include "peerlink/PeerLinkClient.hpp"

#include <XLink/XLink.h>

#include <algorithm>
#include <thread>
#include <utility>

#include "peerlink/PeerLinkXLink.hpp"
#include "utility/Logging.hpp"

namespace dai {
namespace peerlink {

namespace {

// How often a probe tries a refused connection again
constexpr std::chrono::milliseconds PROBE_RETRY_INTERVAL{20};
// Time for the XLink calls of a probe beyond its own time limit, before the probe's link is closed
constexpr std::chrono::milliseconds PROBE_CLOSE_MARGIN{200};

// Connects an XLink client to host:port within `timeout`. XLink takes numeric IPv4 addresses only.
// @returns The link, or an invalid handle with the reason
LinkHandle connectLink(const std::string& host, std::uint16_t port, std::chrono::milliseconds timeout, std::string& error) {
    initializeXLink();
    std::string devicePath = host + ":" + std::to_string(port);
    XLinkHandler_t handler{};
    handler.devicePath = devicePath.data();
    handler.protocol = X_LINK_TCP_IP;
    const auto status = XLinkConnectWithTimeout(&handler, static_cast<unsigned int>(std::max<std::int64_t>(timeout.count(), 1)));
    if(status != X_LINK_SUCCESS) {
        error = XLinkErrorToStr(status);
        return LinkHandle{};
    }
    return linkOpened(static_cast<linkId_t>(handler.linkId));
}

}  // namespace

std::optional<std::string> probe(const std::string& host, std::uint16_t port, std::chrono::milliseconds timeout) {
    // The whole probe fits in `timeout`, plus closing the link: the device answers the probePeer RPC within it
    using std::chrono::steady_clock;
    const auto deadline = steady_clock::now() + timeout;
    const auto remaining = [deadline]() {
        return std::max(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - steady_clock::now()), std::chrono::milliseconds(1));
    };
    std::string error;
    LinkHandle link;
    while(true) {
        link = connectLink(host, port, remaining(), error);
        if(link.valid()) break;
        // Between two connections the listener's port is closed for a moment: try again within the time limit
        if(steady_clock::now() + PROBE_RETRY_INTERVAL >= deadline) return std::nullopt;
        std::this_thread::sleep_for(PROBE_RETRY_INTERVAL);
    }
    std::optional<std::string> listenerId;
    // A listener that stops answering mid-probe would hold the probe (and the RPC thread that runs it) in XLink
    LinkDeadline probeDeadline(link, remaining() + PROBE_CLOSE_MARGIN);
    // A listener that is gone mid-probe brings the link down, instead of the probe waiting for it
    if(XLinkSetKeepAlive(link.id, 1000) == X_LINK_SUCCESS) {
        const auto control = XLinkOpenStream(link.id, PEERLINK_CONTROL_STREAM, static_cast<int>(PEERLINK_MAX_CONTROL_MESSAGE_SIZE));
        Hello hello;
        hello.probe = true;
        nlohmann::json replyJson;
        if(control != INVALID_STREAM_ID && writeControl(control, toJson(hello)) && readControl(control, remaining(), replyJson) == ReadStatus::OK) {
            try {
                const auto reply = replyFromJson(replyJson);
                if(reply.status == ReplyStatus::OK) listenerId = reply.listenerId;
            } catch(const std::exception&) {
                // Not a peer-link listener
            }
        }
    }
    probeDeadline.cancel();
    closeLink(link);
    return listenerId;
}

const char* toString(ConnectStatus status) {
    switch(status) {
        case ConnectStatus::CONNECTED:
            return "connected";
        case ConnectStatus::UNREACHABLE:
            return "unreachable";
        case ConnectStatus::UNKNOWN_STREAM:
            return "stream not registered yet";
        case ConnectStatus::BAD_TOKEN:
            return "token mismatch";
        case ConnectStatus::BAD_VERSION:
            return "protocol version mismatch";
        case ConnectStatus::PROTOCOL_ERROR:
            return "protocol error";
    }
    return "unknown";
}

// PeerLinkClient

PeerLinkClient::PeerLinkClient(Config config) : config(std::move(config)), endpoints(this->config.endpoints) {}

PeerLinkClient::~PeerLinkClient() {
    disconnect();
}

void PeerLinkClient::setEndpoints(std::vector<std::string> newEndpoints) {
    std::lock_guard<std::mutex> lock(endpointsMutex);
    endpoints = std::move(newEndpoints);
}

ConnectStatus PeerLinkClient::connect(std::string* detail) {
    disconnect();
    std::string details;
    std::vector<std::string> targets;
    {
        std::lock_guard<std::mutex> lock(endpointsMutex);
        targets = endpoints;
    }
    for(const auto& target : targets) {
        if(interrupted) {
            details = "interrupted";
            break;
        }
        std::string reason;
        const auto status = connectEndpoint(target, reason);
        if(status == ConnectStatus::CONNECTED) {
            return status;
        }
        if(status != ConnectStatus::UNREACHABLE && status != ConnectStatus::PROTOCOL_ERROR) {
            // The producer answered; another address of the same device would answer the same
            if(detail) *detail = reason;
            return status;
        }
        if(!details.empty()) details += "; ";
        details += reason;
    }
    if(detail) *detail = targets.empty() ? "no producer endpoint" : details;
    return ConnectStatus::UNREACHABLE;
}

ConnectStatus PeerLinkClient::connectEndpoint(const std::string& target, std::string& detail) {
    const auto parsed = parseEndpoint(target);
    if(!parsed) {
        detail = "malformed endpoint '" + target + "'";
        return ConnectStatus::UNREACHABLE;
    }
    std::string error;
    const auto candidate = connectLink(parsed->host, parsed->port, config.connectTimeout, error);
    if(!candidate.valid()) {
        detail = target + ": " + error;
        return ConnectStatus::UNREACHABLE;
    }
    {
        // From here on interrupt() closes the link, which unblocks the handshake
        std::lock_guard<std::mutex> lock(linkMutex);
        if(interrupted) {
            closeLink(candidate);
            detail = "interrupted";
            return ConnectStatus::UNREACHABLE;
        }
        link = candidate;
        connected = true;
    }
    auto fail = [&](ConnectStatus status, const std::string& reason) {
        disconnect();
        detail = target + ": " + reason;
        return status;
    };

    // A producer that stops answering mid-handshake would hold this thread in an XLink call for good
    LinkDeadline deadline(candidate, 3 * config.connectTimeout);
    // A producer that is gone brings the link down, and a receive() returns, instead of waiting for good
    if(XLinkSetKeepAlive(candidate.id, static_cast<unsigned int>(config.keepAliveTimeout.count())) != X_LINK_SUCCESS) {
        return fail(ConnectStatus::PROTOCOL_ERROR, "cannot turn on keepalive");
    }
    const auto control = XLinkOpenStream(candidate.id, PEERLINK_CONTROL_STREAM, static_cast<int>(PEERLINK_MAX_CONTROL_MESSAGE_SIZE));
    if(control == INVALID_STREAM_ID) {
        return fail(ConnectStatus::PROTOCOL_ERROR, "no peer-link control stream");
    }
    Hello hello;
    hello.token = config.token;
    hello.streamName = config.streamName;
    hello.consumerId = config.consumerId;
    nlohmann::json replyJson;
    if(!writeControl(control, toJson(hello)) || readControl(control, config.connectTimeout, replyJson) != ReadStatus::OK) {
        return fail(ConnectStatus::PROTOCOL_ERROR, "no peer-link reply");
    }
    Reply reply;
    try {
        reply = replyFromJson(replyJson);
    } catch(const std::exception& ex) {
        return fail(ConnectStatus::PROTOCOL_ERROR, ex.what());
    }
    if(!config.listenerId.empty() && reply.listenerId != config.listenerId) {
        // Another device has this address now (a DHCP lease changed hands, for example)
        return fail(ConnectStatus::UNREACHABLE, "listener '" + reply.listenerId + "' is not the producer '" + config.listenerId + "'");
    }
    switch(reply.status) {
        case ReplyStatus::OK: {
            // Size 1: this side only reads the stream, the producer sets the size it writes with
            const auto stream = XLinkOpenStream(candidate.id, config.streamName.c_str(), 1);
            if(stream == INVALID_STREAM_ID) {
                return fail(ConnectStatus::PROTOCOL_ERROR, "cannot open stream '" + config.streamName + "'");
            }
            deadline.cancel();
            if(deadline.expired()) {
                return fail(ConnectStatus::PROTOCOL_ERROR, "no answer within the handshake time limit");
            }
            dataStream = stream;
            endpoint = target;
            lastError.clear();
            return ConnectStatus::CONNECTED;
        }
        case ReplyStatus::RETRY_UNKNOWN_STREAM:
            return fail(ConnectStatus::UNKNOWN_STREAM, "(" + reply.listenerId + ") " + toString(ConnectStatus::UNKNOWN_STREAM));
        case ReplyStatus::BAD_TOKEN:
            return fail(ConnectStatus::BAD_TOKEN, "(" + reply.listenerId + ") " + toString(ConnectStatus::BAD_TOKEN));
        case ReplyStatus::BAD_VERSION:
            return fail(ConnectStatus::BAD_VERSION,
                        "(" + reply.listenerId + ") " + toString(ConnectStatus::BAD_VERSION) + ", producer version " + std::to_string(reply.version)
                            + ", this version " + std::to_string(PEERLINK_PROTOCOL_VERSION));
    }
    return fail(ConnectStatus::PROTOCOL_ERROR, "unknown reply status");
}

std::shared_ptr<ADatatype> PeerLinkClient::receive() {
    if(!connected) {
        lastError = "not connected";
        return nullptr;
    }
    auto message = readMessage(dataStream, lastError);
    if(message == nullptr) {
        if(interrupted) lastError = "interrupted";
        disconnect();
    }
    return message;
}

void PeerLinkClient::disconnect() {
    std::lock_guard<std::mutex> lock(linkMutex);
    const auto current = link;
    link = LinkHandle{};
    connected = false;
    dataStream = INVALID_STREAM_ID;
    endpoint.clear();
    closeLink(current);
}

void PeerLinkClient::interrupt() {
    std::lock_guard<std::mutex> lock(linkMutex);
    interrupted = true;
    // A receive() in progress returns; it finds the link closed already
    const auto current = link;
    link = LinkHandle{};
    connected = false;
    closeLink(current);
}

// PeerLinkReceiver

PeerLinkReceiver::PeerLinkReceiver(Config config) : config(std::move(config)), client(this->config.client), retryInterval(this->config.minRetryInterval) {}

PeerLinkReceiver::~PeerLinkReceiver() {
    stop();
}

spdlog::logger& PeerLinkReceiver::log() const {
    return config.logger ? *config.logger : Logging::getInstance().logger;
}

std::shared_ptr<ADatatype> PeerLinkReceiver::receive() {
    const auto& name = config.client.streamName;
    while(!stopped) {
        if(!client.isConnected()) {
            std::string detail;
            const auto status = client.connect(&detail);
            if(stopped) break;
            if(status != ConnectStatus::CONNECTED) {
                // Log a new kind of failure once, repeats only at debug level
                const bool repeated = lastFailure == status;
                lastFailure = status;
                if(repeated || status == ConnectStatus::UNKNOWN_STREAM) {
                    log().debug("Peer-link stream '{}': {} ({}), retrying", name, toString(status), detail);
                } else if(status == ConnectStatus::BAD_TOKEN || status == ConnectStatus::BAD_VERSION) {
                    log().warn("Peer-link stream '{}': {} ({}), retrying", name, toString(status), detail);
                } else {
                    log().info("Peer-link stream '{}': {} ({}), retrying", name, toString(status), detail);
                }
                if(!waitRetry(retryInterval)) break;
                retryInterval = std::min(retryInterval * 2, config.maxRetryInterval);
                continue;
            }
            lastFailure.reset();
            deliveredOnConnection = false;
            connected = true;
            connections++;
            log().info("Peer-link stream '{}': connected to {}", name, client.getEndpoint());
        }
        const auto endpoint = client.getEndpoint();
        auto message = client.receive();
        if(message != nullptr) {
            if(!deliveredOnConnection) {
                deliveredOnConnection = true;
                retryInterval = config.minRetryInterval;
            }
            return message;
        }
        connected = false;
        if(stopped) break;
        log().info("Peer-link stream '{}': connection to {} lost ({}), reconnecting", name, endpoint, client.getLastError());
        if(!deliveredOnConnection) {
            // Lost before the first message (a message this end cannot parse, for example): back off instead of
            // reconnecting in a tight loop
            if(!waitRetry(retryInterval)) break;
            retryInterval = std::min(retryInterval * 2, config.maxRetryInterval);
        }
    }
    connected = false;
    return nullptr;
}

void PeerLinkReceiver::stop() {
    {
        std::lock_guard<std::mutex> lock(waitMutex);
        stopped = true;
    }
    client.interrupt();
    waitCv.notify_all();
}

void PeerLinkReceiver::setEndpoints(std::vector<std::string> endpoints) {
    client.setEndpoints(std::move(endpoints));
    {
        std::lock_guard<std::mutex> lock(waitMutex);
        endpointsChanged = true;
    }
    waitCv.notify_all();
}

bool PeerLinkReceiver::waitRetry(std::chrono::milliseconds interval) {
    std::unique_lock<std::mutex> lock(waitMutex);
    waitCv.wait_for(lock, interval, [this]() { return stopped.load() || endpointsChanged; });
    if(endpointsChanged) {
        // New endpoints: try them now, from the shortest interval
        endpointsChanged = false;
        retryInterval = config.minRetryInterval / 2;
    }
    return !stopped;
}

}  // namespace peerlink
}  // namespace dai
