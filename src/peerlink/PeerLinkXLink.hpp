#pragma once

// XLink side of the peer-link transport (see PeerLinkProtocol.hpp): control messages, messages in XLinkOut's packets,
// and the bookkeeping of which peer links went down.

#include <XLink/XLinkPublicDefines.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <nlohmann/json.hpp>
#include <string>
#include <thread>
#include <vector>

#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "depthai/utility/span.hpp"

namespace dai {
namespace peerlink {

/// Time XLink gets to close a link in an orderly way before its connection is cut
constexpr std::chrono::milliseconds PEERLINK_CLOSE_TIMEOUT{500};

/// Initializes XLink once per process (dai::initialize()); the device firmware has done it at start
void initializeXLink();

/**
 * A link that this process opened. XLink link ids have 8 bits and come back after 255 other links, so a link is its
 * id and a generation: a handle of a link that is gone never names a later link with the same id.
 */
struct LinkHandle {
    linkId_t id = INVALID_LINK_ID;
    std::uint64_t generation = 0;

    bool valid() const {
        return id != INVALID_LINK_ID;
    }
    bool operator==(const LinkHandle& other) const {
        return id == other.id && generation == other.generation;
    }
    bool operator!=(const LinkHandle& other) const {
        return !(*this == other);
    }
};

/// Records a link that connect or accept returned
LinkHandle linkOpened(linkId_t link);
/// Whether XLink reported the link as down, or a later link has its id. A link that is down needs no closeLink().
bool isLinkDown(const LinkHandle& link);
/**
 * Brings a link down and waits until XLink has freed it; a link that is down already is left alone. Must not be
 * called with a lock held that an onLinkDown() handler takes: XLink calls the handlers before it frees the link.
 */
void closeLink(const LinkHandle& link);

/**
 * Calls `handler` for each link that goes down, as long as the returned handle lives. The handler runs on an XLink
 * thread before XLink frees the link: it must not call XLink and must not wait for a thread that does. Links that
 * this process did not record with linkOpened() come with generation 0.
 */
std::shared_ptr<void> onLinkDown(std::function<void(const LinkHandle&)> handler);

/**
 * Closes a link unless cancel() comes first. XLink calls such as XLinkOpenStream() wait for the other end without a
 * time limit; an other end that stopped answering (a frozen process, whose operating system still acknowledges
 * keepalive) would hold them for good. Closing the link makes them return.
 */
class LinkDeadline {
   public:
    LinkDeadline(const LinkHandle& link, std::chrono::milliseconds timeout);
    ~LinkDeadline();
    LinkDeadline(const LinkDeadline&) = delete;
    LinkDeadline& operator=(const LinkDeadline&) = delete;
    LinkDeadline(LinkDeadline&&) = delete;
    LinkDeadline& operator=(LinkDeadline&&) = delete;

    /// Keeps the link open; waits when the deadline is closing it right now
    void cancel();
    /// Whether the deadline closed the link
    bool expired() const {
        return fired;
    }

   private:
    std::mutex mutex;
    std::condition_variable cv;
    bool cancelled = false;
    std::atomic<bool> fired{false};
    std::thread thread;
};

enum class ReadStatus : std::uint8_t {
    OK,
    TIMEOUT,
    /// The link went down (or the stream is invalid)
    LINK_DOWN,
    /// Not a control message of this protocol
    MALFORMED,
};

/// Writes one control message (a Hello or a Reply as JSON). False when the link is down.
bool writeControl(streamId_t stream, const nlohmann::json& message);
/// Reads one control message
ReadStatus readControl(streamId_t stream, std::chrono::milliseconds timeout, nlohmann::json& message);

/// One XLink packet of a message: its data (none for a MessageGroup) and its serialized metadata
struct MessagePacket {
    span<const std::uint8_t> data;
    std::vector<std::uint8_t> metadata;
    std::size_t size() const {
        return data.size() + metadata.size();
    }
};

/**
 * The packets a message is written as: a MessageGroup is the group packet, then the packets of its parts.
 * @returns False, with the reason, for a message that cannot be written: an empty message or MessageGroup part, or a
 * packet above PEERLINK_MAX_PAYLOAD_SIZE. A group packet announces its parts, so all of them are checked up front.
 */
bool toPackets(const std::shared_ptr<ADatatype>& message, std::vector<MessagePacket>& packets, std::string& problem);
/// Writes the packets of a message; stops at the first failure
XLinkError_t writePackets(streamId_t stream, const std::vector<MessagePacket>& packets);

/**
 * Reads one message, with all parts of a MessageGroup
 * @returns nullptr, with the reason, when the link is down or a packet cannot be parsed
 */
std::shared_ptr<ADatatype> readMessage(streamId_t stream, std::string& error);

}  // namespace peerlink
}  // namespace dai
