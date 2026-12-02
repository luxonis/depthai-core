#include "PeerLinkOut.hpp"

// std
#include <chrono>
#include <functional>

// project
#include "utilities/FpsLimit.hpp"
#include "utilities/PeerLinkService.hpp"

namespace dai {
namespace gate {

namespace {

constexpr std::chrono::seconds STATS_INTERVAL{5};

// Unregisters the stream on any exit of run(), also when a closed input throws
struct UnregisterOnExit {
    std::function<void()> unregister;
    UnregisterOnExit(const UnregisterOnExit&) = delete;
    UnregisterOnExit& operator=(const UnregisterOnExit&) = delete;
    UnregisterOnExit(UnregisterOnExit&&) = delete;
    UnregisterOnExit& operator=(UnregisterOnExit&&) = delete;
    ~UnregisterOnExit() {
        unregister();
    }
};

}  // namespace

void PeerLinkOut::run() {
    using namespace std::chrono;
    logger->info("{} running on device, stream '{}'", getName(), properties.streamName);
    const UnregisterOnExit unregisterOnExit{[this]() { unregister(); }};

    std::shared_ptr<peerlink::PeerLinkStream> current;
    try {
        auto started = PeerLinkService::getInstance().getListener();
        std::lock_guard<std::mutex> lock(streamMutex);
        if(!stopping) {
            listener = std::move(started);
            stream = listener->registerStream(properties.streamName, properties.token);
            current = stream;
            logger->info("Serving stream '{}' on port {}", properties.streamName, listener->getPort());
        }
    } catch(const std::exception& ex) {
        // A stream name that is taken (the host makes them unique per pipeline). Failing the node would stop this
        // device's whole pipeline, its other streams included: the messages are dropped instead.
        logger->error("{} cannot serve stream '{}', its messages are dropped: {}", getName(), properties.streamName, ex.what());
    }

    auto tPrevMessage = steady_clock::now();
    auto tPrevSecond = tPrevMessage;
    auto tPrevStats = tPrevMessage;
    int messageCounter = 0;
    peerlink::PeerLinkStream::Stats prevStats;

    while(mainLoop()) {
        std::shared_ptr<ADatatype> message;
        {
            auto blockEvent = this->inputBlockEvent();
            message = input.get<ADatatype>();
        }
        if(message == nullptr || current == nullptr) continue;

        if(skipForFpsLimit(properties.maxFpsLimit, tPrevMessage, tPrevSecond, messageCounter)) continue;
        const auto now = steady_clock::now();
        // Without a consumer the message is dropped right away; a consumer that reads slowly holds up this node only
        // (XLink flow control), its non-blocking input queue then drops instead of stalling the producing nodes
        bool sent = false;
        {
            auto blockEvent = this->outputBlockEvent();
            sent = current->send(message);
        }
        if(sent) {
            messageCounter++;
            tPrevMessage = steady_clock::now();
        }

        if(now - tPrevStats >= STATS_INTERVAL && logger->should_log(spdlog::level::debug)) {
            const auto stats = current->getStats();
            const double seconds = duration<double>(now - tPrevStats).count();
            logger->debug("Stream '{}': {:.1f} msg/s, {:.1f} MB/s sent, {} dropped (no consumer or send failure)",
                          properties.streamName,
                          static_cast<double>(stats.sent - prevStats.sent) / seconds,
                          static_cast<double>(stats.bytesSent - prevStats.bytesSent) / seconds / 1e6,
                          stats.dropped - prevStats.dropped);
            prevStats = stats;
            tPrevStats = now;
        }
    }
}

void PeerLinkOut::onStop() {
    {
        std::lock_guard<std::mutex> lock(streamMutex);
        stopping = true;
    }
    unregister();
}

void PeerLinkOut::unregister() {
    std::shared_ptr<peerlink::PeerLinkListener> currentListener;
    std::shared_ptr<peerlink::PeerLinkStream> currentStream;
    {
        std::lock_guard<std::mutex> lock(streamMutex);
        currentListener = listener;
        currentStream = std::move(stream);
        stream.reset();
    }
    // Outside streamMutex: unregistering closes the consumer's link, which waits for XLink
    if(currentListener != nullptr && currentStream != nullptr) {
        currentListener->unregisterStream(currentStream);
    }
}

}  // namespace gate
}  // namespace dai
