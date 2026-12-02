#pragma once

// Producer side of the peer-link transport (see PeerLinkProtocol.hpp)

#include <XLink/XLinkPublicDefines.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "peerlink/PeerLinkProtocol.hpp"
#include "peerlink/PeerLinkXLink.hpp"

namespace spdlog {
class logger;
}

namespace dai {
namespace peerlink {

class PeerLinkListener;

/**
 * One stream of a producer. It sends to at most one consumer; with no consumer attached, messages are dropped, so the
 * producing pipeline never waits for a consumer to connect.
 */
class PeerLinkStream {
   public:
    struct Stats {
        std::uint64_t sent = 0;
        /// Messages dropped because no consumer was attached, the message could not be sent, or the send failed
        std::uint64_t dropped = 0;
        std::uint64_t bytesSent = 0;
        /// Consumers accepted so far
        std::uint64_t connections = 0;
    };

    PeerLinkStream(std::string name, const Token& token, std::shared_ptr<spdlog::logger> logger);
    ~PeerLinkStream();
    PeerLinkStream(const PeerLinkStream&) = delete;
    PeerLinkStream& operator=(const PeerLinkStream&) = delete;
    PeerLinkStream(PeerLinkStream&&) = delete;
    PeerLinkStream& operator=(PeerLinkStream&&) = delete;

    /**
     * Sends a message to the attached consumer. Blocks while the consumer has not read the messages before (XLink
     * flow control); a consumer that is gone (keepalive) or replaced unblocks it. A message the consumer cannot take
     * (an empty message or MessageGroup part, or a packet above PEERLINK_MAX_PAYLOAD_SIZE) is dropped, and the
     * consumer stays.
     * @returns False when the message was dropped
     */
    bool send(const std::shared_ptr<ADatatype>& message);

    bool hasConsumer() const;
    Stats getStats() const;
    const std::string& getName() const {
        return name;
    }
    const Token& getToken() const {
        return token;
    }

   private:
    friend class PeerLinkListener;

    struct Consumer {
        LinkHandle link;
        std::string description;
        // Used by send() only, under sendMutex
        streamId_t stream = INVALID_STREAM_ID;
        std::size_t streamSize = 0;
    };

    // Makes the link the consumer. The previous consumer is closed: a restarted consumer may leave a link behind that
    // is not down yet, and the newest consumer wins.
    void attach(const LinkHandle& link, const std::string& description);
    // Closes the consumer's link, if any
    void detach(const char* reason);
    // XLink reports the link as down: forget the consumer, without calling XLink
    void linkDown(const LinkHandle& link);
    // Drops `consumer` and closes its link, unless another consumer replaced it meanwhile
    void disconnect(const std::shared_ptr<Consumer>& consumer, const char* reason);
    std::shared_ptr<Consumer> currentConsumer() const;
    spdlog::logger& log() const;

    const std::string name;
    const Token token;
    const std::shared_ptr<spdlog::logger> logger;

    // Held for the whole send of a message, so the packets of two messages never interleave
    std::mutex sendMutex;
    // Guards consumer; never held while calling XLink
    mutable std::mutex consumerMutex;
    std::shared_ptr<Consumer> consumer;

    std::atomic<std::uint64_t> sent{0};
    std::atomic<std::uint64_t> dropped{0};
    std::atomic<std::uint64_t> bytesSent{0};
    std::atomic<std::uint64_t> connections{0};
};

/**
 * Accepts consumers as an XLink server on one TCP port and hands each to the stream it names in its Hello. Also
 * answers probes, so a host can check that one device reaches another before it chooses a direct link.
 */
class PeerLinkListener {
   public:
    struct Config {
        std::string bindAddress = "0.0.0.0";
        std::uint16_t port = PEERLINK_DEFAULT_PORT;
        /// Returned in every reply, see PeerLinkInfo::listenerId
        std::string listenerId;
        /// For a client to ping after it connects, and to send its Hello
        std::chrono::milliseconds handshakeTimeout{2000};
        /// A consumer that does not acknowledge for this long is gone (XLinkSetKeepAlive)
        std::chrono::milliseconds keepAliveTimeout{3000};
        /// Logger for connection events; the depthai logger when null
        std::shared_ptr<spdlog::logger> logger;
    };

    explicit PeerLinkListener(Config config);
    ~PeerLinkListener();
    PeerLinkListener(const PeerLinkListener&) = delete;
    PeerLinkListener& operator=(const PeerLinkListener&) = delete;
    PeerLinkListener(PeerLinkListener&&) = delete;
    PeerLinkListener& operator=(PeerLinkListener&&) = delete;

    /**
     * Starts accepting on the port. When the port is taken (a previous session that is still exiting), the listener
     * logs it and tries again until the port is free; consumers retry meanwhile.
     */
    void start();
    /// Stops accepting and disconnects all consumers. Registered streams stay registered.
    void stop();
    bool isRunning() const {
        return running;
    }
    std::uint16_t getPort() const {
        return config.port;
    }
    const std::string& getListenerId() const {
        return config.listenerId;
    }

    /// Registers a stream. @throws std::runtime_error when a stream with this name is already registered
    std::shared_ptr<PeerLinkStream> registerStream(const std::string& name, const Token& token);
    /// Unregisters the stream and disconnects its consumer
    void unregisterStream(const std::shared_ptr<PeerLinkStream>& stream);

   private:
    // A handshake runs on its own thread, so a slow or silent consumer never holds up the others
    struct Handshake {
        std::thread thread;
        std::shared_ptr<std::atomic<bool>> done;
    };

    void acceptLoop();
    void handleConnection(const LinkHandle& link);
    // Joins the finished handshake threads, or all of them
    void joinHandshakes(bool all);
    std::vector<std::shared_ptr<PeerLinkStream>> currentStreams() const;
    spdlog::logger& log() const;

    const Config config;
    std::atomic<bool> running{false};
    std::thread acceptThread;
    // Only used by the accept thread
    std::vector<Handshake> handshakes;
    // Forgets the consumers whose link went down
    std::shared_ptr<void> linkDownSubscription;

    mutable std::mutex streamsMutex;
    std::unordered_map<std::string, std::shared_ptr<PeerLinkStream>> streams;
};

}  // namespace peerlink
}  // namespace dai
