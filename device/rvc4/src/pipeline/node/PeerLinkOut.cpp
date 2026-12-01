#include "PeerLinkOut.hpp"

// std
#include <chrono>
#include <cmath>
#include <functional>

// project
#include "utilities/FpsLimit.hpp"
#include "utilities/PeerLinkService.hpp"

namespace dai {
namespace gate {

namespace {

constexpr std::chrono::seconds STATS_INTERVAL{5};
// How often a PeerLinkOut whose listener could not start tries again
constexpr std::chrono::seconds REGISTER_RETRY_INTERVAL{2};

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

std::shared_ptr<peerlink::PeerLinkStream> PeerLinkOut::tryRegister(bool firstAttempt) {
    try {
        // Outside streamMutex: starting the listener can retry for a while, onStop() must not wait for that. Later
        // attempts try the port once, so the node thread does not block for long.
        auto started = PeerLinkService::getInstance().getListener(firstAttempt);
        std::lock_guard<std::mutex> lock(streamMutex);
        listener = std::move(started);
        stream = listener->registerStream(properties.streamName, properties.token);
        logger->info("Serving stream '{}' on port {}", properties.streamName, listener->getPort());
        return stream;
    } catch(const std::exception& ex) {
        // The port may still be held by a previous session. Failing the node would stop this device's whole
        // pipeline, its other streams included: retry instead, the consuming device keeps retrying too.
        if(firstAttempt) {
            logger->warn("{} cannot serve stream '{}' yet, retrying every {} s: {}",
                         getName(),
                         properties.streamName,
                         std::chrono::duration_cast<std::chrono::seconds>(REGISTER_RETRY_INTERVAL).count(),
                         ex.what());
        }
        return nullptr;
    }
}

void PeerLinkOut::run() {
    using namespace std::chrono;
    logger->info("{} running on device, stream '{}'", getName(), properties.streamName);
    const UnregisterOnExit unregisterOnExit{[this]() { unregister(); }};

    std::shared_ptr<peerlink::PeerLinkStream> current = tryRegister(true);
    auto tNextRegister = steady_clock::now() + REGISTER_RETRY_INTERVAL;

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
        if(message == nullptr) continue;

        if(current == nullptr) {
            // Not serving the stream yet: drop the message, and retry now and then
            if(steady_clock::now() < tNextRegister) continue;
            current = tryRegister(false);
            tNextRegister = steady_clock::now() + REGISTER_RETRY_INTERVAL;
            if(current == nullptr) continue;
        }

        if(skipForFpsLimit(properties.maxFpsLimit, tPrevMessage, tPrevSecond, messageCounter)) continue;
        const auto now = steady_clock::now();
        // Without a consumer the message is dropped right away; a slow consumer back-pressures this node only,
        // its non-blocking input queue then drops instead of stalling the producing nodes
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
    unregister();
}

void PeerLinkOut::unregister() {
    std::lock_guard<std::mutex> lock(streamMutex);
    if(listener != nullptr && stream != nullptr) {
        listener->unregisterStream(stream);
    }
    stream.reset();
}

}  // namespace gate
}  // namespace dai
