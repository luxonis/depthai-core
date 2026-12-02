#include "peerlink/PeerLinkListener.hpp"

#include <XLink/XLink.h>

#include <algorithm>
#include <stdexcept>
#include <utility>

#include "depthai/xlink/XLinkConstants.hpp"
#include "peerlink/PeerLinkXLink.hpp"
#include "spdlog/fmt/fmt.h"
#include "utility/Logging.hpp"

namespace dai {
namespace peerlink {

namespace {

// Connections beyond this many unfinished handshakes are closed right away
constexpr std::size_t MAX_PENDING_HANDSHAKES = 16;
// How often the listener tries a port that is taken
constexpr std::chrono::milliseconds ACCEPT_RETRY_INTERVAL{200};
// What the stream of a consumer can hold at first, as XLinkOut's stream; it grows for a larger packet
constexpr std::size_t INITIAL_STREAM_SIZE = device::XLINK_USB_BUFFER_MAX_SIZE;

}  // namespace

// PeerLinkStream

PeerLinkStream::PeerLinkStream(std::string name, const Token& token, std::shared_ptr<spdlog::logger> logger)
    : name(std::move(name)), token(token), logger(std::move(logger)) {}

PeerLinkStream::~PeerLinkStream() = default;

spdlog::logger& PeerLinkStream::log() const {
    return logger ? *logger : Logging::getInstance().logger;
}

std::shared_ptr<PeerLinkStream::Consumer> PeerLinkStream::currentConsumer() const {
    std::lock_guard<std::mutex> lock(consumerMutex);
    return consumer;
}

bool PeerLinkStream::send(const std::shared_ptr<ADatatype>& message) {
    std::lock_guard<std::mutex> sendLock(sendMutex);
    const auto current = currentConsumer();
    if(current == nullptr) {
        dropped++;
        return false;
    }
    std::vector<MessagePacket> packets;
    std::string problem;
    if(!toPackets(message, packets, problem)) {
        dropped++;
        log().warn("Peer-link stream '{}': dropped {}", name, problem);
        return false;
    }
    std::size_t largest = 0;
    std::uint64_t total = 0;
    for(const auto& packet : packets) {
        largest = std::max(largest, packet.size());
        total += packet.size();
    }
    // As XLinkOut: the stream grows when a packet does not fit
    if(current->stream == INVALID_STREAM_ID || largest > current->streamSize) {
        const auto size = std::max(largest, INITIAL_STREAM_SIZE);
        const auto stream = XLinkOpenStream(current->link.id, name.c_str(), static_cast<int>(size));
        if(stream == INVALID_STREAM_ID) {
            dropped++;
            disconnect(current, "cannot open the stream");
            return false;
        }
        current->stream = stream;
        current->streamSize = size;
    }
    const auto status = writePackets(current->stream, packets);
    if(status != X_LINK_SUCCESS) {
        dropped++;
        disconnect(current, XLinkErrorToStr(status));
        return false;
    }
    sent++;
    bytesSent += total;
    return true;
}

bool PeerLinkStream::hasConsumer() const {
    return currentConsumer() != nullptr;
}

PeerLinkStream::Stats PeerLinkStream::getStats() const {
    Stats stats;
    stats.sent = sent;
    stats.dropped = dropped;
    stats.bytesSent = bytesSent;
    stats.connections = connections;
    return stats;
}

void PeerLinkStream::attach(const LinkHandle& link, const std::string& description) {
    auto attached = std::make_shared<Consumer>();
    attached->link = link;
    attached->description = description;
    std::shared_ptr<Consumer> previous;
    {
        std::lock_guard<std::mutex> lock(consumerMutex);
        previous = std::move(consumer);
        consumer = attached;
    }
    connections++;
    if(previous != nullptr) {
        log().info("Peer-link stream '{}': consumer {} replaces {}", name, description, previous->description);
        // Unblocks a send to the previous consumer, which may be stuck on a link that is not down yet
        closeLink(previous->link);
    }
    log().info("Peer-link stream '{}': consumer {} connected", name, description);
}

void PeerLinkStream::detach(const char* reason) {
    std::shared_ptr<Consumer> current;
    {
        std::lock_guard<std::mutex> lock(consumerMutex);
        current = std::move(consumer);
        consumer.reset();
    }
    if(current != nullptr) {
        log().info("Peer-link stream '{}': consumer {} disconnected ({})", name, current->description, reason);
        closeLink(current->link);
    }
}

void PeerLinkStream::linkDown(const LinkHandle& link) {
    std::shared_ptr<Consumer> current;
    {
        std::lock_guard<std::mutex> lock(consumerMutex);
        if(consumer == nullptr || consumer->link != link) return;
        current = std::move(consumer);
        consumer.reset();
    }
    log().info("Peer-link stream '{}': consumer {} disconnected (link down)", name, current->description);
}

void PeerLinkStream::disconnect(const std::shared_ptr<Consumer>& stale, const char* reason) {
    {
        std::lock_guard<std::mutex> lock(consumerMutex);
        if(consumer != stale) return;
        consumer.reset();
    }
    log().info("Peer-link stream '{}': consumer {} disconnected ({})", name, stale->description, reason);
    closeLink(stale->link);
}

// PeerLinkListener

PeerLinkListener::PeerLinkListener(Config config) : config(std::move(config)) {
    if(this->config.listenerId.size() > PEERLINK_MAX_LISTENER_ID_LENGTH) {
        throw std::invalid_argument("Peer-link listener id is too long");
    }
}

PeerLinkListener::~PeerLinkListener() {
    stop();
}

spdlog::logger& PeerLinkListener::log() const {
    return config.logger ? *config.logger : Logging::getInstance().logger;
}

std::vector<std::shared_ptr<PeerLinkStream>> PeerLinkListener::currentStreams() const {
    std::lock_guard<std::mutex> lock(streamsMutex);
    std::vector<std::shared_ptr<PeerLinkStream>> current;
    current.reserve(streams.size());
    for(const auto& entry : streams) current.push_back(entry.second);
    return current;
}

void PeerLinkListener::start() {
    if(running) return;
    initializeXLink();
    linkDownSubscription = onLinkDown([this](const LinkHandle& link) {
        for(const auto& stream : currentStreams()) stream->linkDown(link);
    });
    running = true;
    acceptThread = std::thread([this]() { acceptLoop(); });
    log().info("Peer-link listener '{}' accepting on {}", config.listenerId, formatEndpoint(config.bindAddress, config.port));
}

void PeerLinkListener::stop() {
    if(!running && !acceptThread.joinable()) return;
    running = false;
    // The accept thread waits in accept(): a connection of our own wakes it, and the accept thread closes it
    const std::string wakeHost = config.bindAddress == "0.0.0.0" ? "127.0.0.1" : config.bindAddress;
    std::string devicePath = formatEndpoint(wakeHost, config.port);
    std::atomic<bool> joined{false};
    std::thread joiner([this, &joined]() {
        acceptThread.join();
        joined = true;
    });
    std::vector<LinkHandle> wakeLinks;
    while(!joined) {
        XLinkHandler_t handler{};
        handler.devicePath = devicePath.data();
        handler.protocol = X_LINK_TCP_IP;
        if(XLinkConnectWithTimeout(&handler, 500) == X_LINK_SUCCESS) {
            wakeLinks.push_back(linkOpened(static_cast<linkId_t>(handler.linkId)));
        }
        for(int i = 0; i < 10 && !joined; i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    joiner.join();
    for(const auto& link : wakeLinks) {
        // Closed from the accept thread's end, normally down by now; closed here only when it is not
        for(int i = 0; i < 50 && !isLinkDown(link); i++) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        closeLink(link);
    }
    for(const auto& stream : currentStreams()) {
        stream->detach("listener stopped");
    }
    linkDownSubscription.reset();
}

std::shared_ptr<PeerLinkStream> PeerLinkListener::registerStream(const std::string& name, const Token& token) {
    if(name.empty() || name.size() > PEERLINK_MAX_STREAM_NAME_LENGTH) {
        throw std::invalid_argument("Invalid peer-link stream name '" + name + "'");
    }
    std::lock_guard<std::mutex> lock(streamsMutex);
    if(streams.count(name) > 0) {
        throw std::runtime_error("Peer-link stream '" + name + "' is already registered");
    }
    auto stream = std::make_shared<PeerLinkStream>(name, token, config.logger);
    streams.emplace(name, stream);
    return stream;
}

void PeerLinkListener::unregisterStream(const std::shared_ptr<PeerLinkStream>& stream) {
    if(stream == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(streamsMutex);
        const auto it = streams.find(stream->getName());
        if(it != streams.end() && it->second == stream) {
            streams.erase(it);
        }
    }
    stream->detach("stream closed");
}

void PeerLinkListener::acceptLoop() {
    const auto address = formatEndpoint(config.bindAddress, config.port);
    bool reportedFailure = false;
    while(running) {
        joinHandshakes(false);
        std::string devicePath = address;
        XLinkHandler_t handler{};
        handler.devicePath = devicePath.data();
        handler.protocol = X_LINK_TCP_IP;
        // Waits for a connection; a client that connects and does not ping is closed after the handshake timeout
        const auto status = XLinkServerOnlyWithTimeout(&handler, static_cast<unsigned int>(config.handshakeTimeout.count()));
        if(status == X_LINK_SUCCESS) {
            const auto link = linkOpened(static_cast<linkId_t>(handler.linkId));
            if(!running) {
                // stop()'s own connection, or a consumer that came just now: nobody serves it any more
                closeLink(link);
                break;
            }
            reportedFailure = false;
            if(handshakes.size() >= MAX_PENDING_HANDSHAKES) {
                log().debug("Peer-link listener: too many handshakes in progress, closing link {}", link.id);
                closeLink(link);
                continue;
            }
            auto done = std::make_shared<std::atomic<bool>>(false);
            auto thread = std::thread([this, link, done]() {
                try {
                    handleConnection(link);
                } catch(const std::exception& ex) {
                    log().warn("Peer-link listener: handshake on link {} failed: {}", link.id, ex.what());
                    closeLink(link);
                }
                *done = true;
            });
            handshakes.push_back(Handshake{std::move(thread), std::move(done)});
            continue;
        }
        if(status == X_LINK_TIMEOUT) {
            log().debug("Peer-link listener: a client connected and did not ping");
            continue;
        }
        // The port is taken (a previous session that is still exiting), or XLink is out of links
        if(!reportedFailure) {
            log().warn("Peer-link listener cannot accept on {} ({}), retrying", address, XLinkErrorToStr(status));
            reportedFailure = true;
        }
        for(auto waited = std::chrono::milliseconds(0); running && waited < ACCEPT_RETRY_INTERVAL; waited += std::chrono::milliseconds(20)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
    joinHandshakes(true);
}

void PeerLinkListener::joinHandshakes(bool all) {
    for(auto it = handshakes.begin(); it != handshakes.end();) {
        if(all || *it->done) {
            it->thread.join();
            it = handshakes.erase(it);
        } else {
            ++it;
        }
    }
}

void PeerLinkListener::handleConnection(const LinkHandle& link) {
    // A consumer that stops answering mid-handshake would hold this thread in an XLink call for good
    LinkDeadline deadline(link, 3 * config.handshakeTimeout);
    // A consumer that is gone brings its link down, and a send to it fails, instead of the link staying open
    if(XLinkSetKeepAlive(link.id, static_cast<unsigned int>(config.keepAliveTimeout.count())) != X_LINK_SUCCESS) {
        log().debug("Peer-link listener: cannot turn on keepalive for link {}", link.id);
        closeLink(link);
        return;
    }
    const auto control = XLinkOpenStream(link.id, PEERLINK_CONTROL_STREAM, static_cast<int>(PEERLINK_MAX_CONTROL_MESSAGE_SIZE));
    if(control == INVALID_STREAM_ID) {
        closeLink(link);
        return;
    }
    nlohmann::json helloJson;
    const auto status = readControl(control, config.handshakeTimeout, helloJson);
    if(status != ReadStatus::OK) {
        log().debug("Peer-link listener: no hello on link {}", link.id);
        closeLink(link);
        return;
    }
    Hello hello;
    try {
        hello = helloFromJson(helloJson);
    } catch(const std::exception& ex) {
        log().debug("Peer-link listener: link {}: {}", link.id, ex.what());
        closeLink(link);
        return;
    }
    const auto peer = hello.consumerId.empty() ? fmt::format("on link {}", link.id) : fmt::format("{} (link {})", hello.consumerId, link.id);

    auto reply = [&](ReplyStatus replyStatus) {
        Reply message;
        message.status = replyStatus;
        message.listenerId = config.listenerId;
        return writeControl(control, toJson(message));
    };
    // A reply that ends the handshake: the consumer reads it and closes the link. Closing it from this side right away
    // could lose the reply, so this side waits for that, and closes the link only when the consumer does not.
    auto replyAndClose = [&](ReplyStatus replyStatus) {
        nlohmann::json ignored;
        if(!reply(replyStatus) || readControl(control, config.handshakeTimeout, ignored) != ReadStatus::LINK_DOWN) {
            closeLink(link);
        }
    };

    if(hello.version != PEERLINK_PROTOCOL_VERSION) {
        log().warn("Peer-link listener: consumer {} uses protocol version {}, this device uses {}", peer, hello.version, PEERLINK_PROTOCOL_VERSION);
        replyAndClose(ReplyStatus::BAD_VERSION);
        return;
    }
    if(hello.probe) {
        log().debug("Peer-link listener: probe {}", peer);
        replyAndClose(ReplyStatus::OK);
        return;
    }
    std::shared_ptr<PeerLinkStream> stream;
    {
        std::lock_guard<std::mutex> lock(streamsMutex);
        const auto it = streams.find(hello.streamName);
        if(it != streams.end()) stream = it->second;
    }
    if(stream == nullptr) {
        log().debug("Peer-link listener: consumer {} asked for unknown stream '{}'", peer, hello.streamName);
        replyAndClose(ReplyStatus::RETRY_UNKNOWN_STREAM);
        return;
    }
    if(stream->getToken() != hello.token) {
        log().warn("Peer-link listener: consumer {} asked for stream '{}' with a token of another pipeline", peer, hello.streamName);
        replyAndClose(ReplyStatus::BAD_TOKEN);
        return;
    }
    if(!reply(ReplyStatus::OK)) {
        closeLink(link);
        return;
    }
    deadline.cancel();
    if(deadline.expired()) return;
    stream->attach(link, peer);
    // unregisterStream() detaches the consumer, and XLink reports a link that goes down: one attached after either,
    // in the meantime, is detached here
    bool registered = false;
    {
        std::lock_guard<std::mutex> lock(streamsMutex);
        const auto it = streams.find(hello.streamName);
        registered = it != streams.end() && it->second == stream;
    }
    if(!registered) {
        stream->detach("stream closed");
    } else if(isLinkDown(link)) {
        stream->linkDown(link);
    }
}

}  // namespace peerlink
}  // namespace dai
