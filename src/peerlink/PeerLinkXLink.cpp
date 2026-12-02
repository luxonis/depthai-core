#include "peerlink/PeerLinkXLink.hpp"

#include <XLink/XLink.h>

#include <mutex>
#include <unordered_map>
#include <utility>

#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"
#include "depthai/utility/Initialization.hpp"
#include "depthai/xlink/XLinkStream.hpp"
#include "peerlink/PeerLinkProtocol.hpp"
#include "spdlog/fmt/fmt.h"

namespace dai {
namespace peerlink {

namespace {

// Which links went down, and who wants to know. XLink reports a link as down once, from the thread of the link,
// before it frees the link. A later link can get the same id, and gets a new generation then.
class LinkRegistry {
   public:
    using Handler = std::function<void(const LinkHandle&)>;

    static LinkRegistry& get() {
        // Never destroyed: XLink threads can report a link after static destructors ran
        static auto* registry = new LinkRegistry();
        return *registry;
    }

    LinkHandle opened(linkId_t link) {
        std::lock_guard<std::mutex> lock(mutex);
        auto& record = records[link];
        record.generation = ++lastGeneration;
        record.down = false;
        return LinkHandle{link, record.generation};
    }

    bool isDown(const LinkHandle& link) {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = records.find(link.id);
        return it == records.end() || it->second.generation != link.generation || it->second.down;
    }

    std::shared_ptr<void> subscribe(Handler handler) {
        std::lock_guard<std::mutex> lock(mutex);
        const int id = nextHandlerId++;
        handlers.emplace(id, std::make_shared<Handler>(std::move(handler)));
        return std::shared_ptr<void>(nullptr, [this, id](void*) {
            {
                std::lock_guard<std::mutex> lock(mutex);
                handlers.erase(id);
            }
            // A call in progress may still use what the handler refers to: wait for it to end
            std::lock_guard<std::mutex> callLock(callMutex);
        });
    }

   private:
    struct Record {
        // 0: a link this process did not record (the host link of the device firmware, a device of the host)
        std::uint64_t generation = 0;
        bool down = false;
    };

    LinkRegistry() {
        XLinkAddLinkDownCb(&LinkRegistry::linkDown);
    }

    static void linkDown(linkId_t id) {
        auto& registry = get();
        // Held while the handlers run, so that unsubscribing waits for them
        std::lock_guard<std::mutex> callLock(registry.callMutex);
        LinkHandle link;
        std::vector<std::shared_ptr<Handler>> toCall;
        {
            std::lock_guard<std::mutex> lock(registry.mutex);
            auto& record = registry.records[id];
            record.down = true;
            link = LinkHandle{id, record.generation};
            for(const auto& entry : registry.handlers) toCall.push_back(entry.second);
        }
        for(const auto& handler : toCall) (*handler)(link);
    }

    // Guards the records and the handlers; never held while a handler runs
    std::mutex mutex;
    std::mutex callMutex;
    std::unordered_map<linkId_t, Record> records;
    std::uint64_t lastGeneration = 0;
    std::unordered_map<int, std::shared_ptr<Handler>> handlers;
    int nextHandlerId = 0;
};

}  // namespace

void initializeXLink() {
    // XLink, then the registry: its callback has to be added to an initialized XLink
    dai::initialize();
    LinkRegistry::get();
}

LinkHandle linkOpened(linkId_t link) {
    return LinkRegistry::get().opened(link);
}

bool isLinkDown(const LinkHandle& link) {
    return LinkRegistry::get().isDown(link);
}

void closeLink(const LinkHandle& link) {
    if(!link.valid() || isLinkDown(link)) return;
    // Sends a reset to the other end and waits for the link to close; cuts the connection when the other end does not
    // answer in time
    XLinkResetRemoteTimeout(link.id, static_cast<int>(PEERLINK_CLOSE_TIMEOUT.count()));
}

std::shared_ptr<void> onLinkDown(std::function<void(const LinkHandle&)> handler) {
    return LinkRegistry::get().subscribe(std::move(handler));
}

LinkDeadline::LinkDeadline(const LinkHandle& link, std::chrono::milliseconds timeout) {
    thread = std::thread([this, link, timeout]() {
        std::unique_lock<std::mutex> lock(mutex);
        if(cv.wait_for(lock, timeout, [this]() { return cancelled; })) return;
        fired = true;
        lock.unlock();
        closeLink(link);
    });
}

LinkDeadline::~LinkDeadline() {
    cancel();
}

void LinkDeadline::cancel() {
    {
        std::lock_guard<std::mutex> lock(mutex);
        cancelled = true;
    }
    cv.notify_all();
    if(thread.joinable()) thread.join();
}

bool writeControl(streamId_t stream, const nlohmann::json& message) {
    const auto text = message.dump();
    if(text.size() > PEERLINK_MAX_CONTROL_MESSAGE_SIZE) return false;
    return XLinkWriteData(stream, reinterpret_cast<const std::uint8_t*>(text.data()), static_cast<int>(text.size())) == X_LINK_SUCCESS;
}

ReadStatus readControl(streamId_t stream, std::chrono::milliseconds timeout, nlohmann::json& message) {
    StreamPacketDesc packet;
    const auto status = XLinkReadMoveDataWithTimeout(stream, &packet, static_cast<unsigned int>(timeout.count()));
    if(status == X_LINK_TIMEOUT) return ReadStatus::TIMEOUT;
    if(status != X_LINK_SUCCESS) return ReadStatus::LINK_DOWN;
    if(packet.data == nullptr || packet.length == 0 || packet.length > PEERLINK_MAX_CONTROL_MESSAGE_SIZE) return ReadStatus::MALFORMED;
    message = nlohmann::json::parse(packet.data, packet.data + packet.length, nullptr, false);
    return message.is_discarded() || !message.is_object() ? ReadStatus::MALFORMED : ReadStatus::OK;
}

bool toPackets(const std::shared_ptr<ADatatype>& message, std::vector<MessagePacket>& packets, std::string& problem) {
    if(message == nullptr) {
        problem = "an empty message or MessageGroup part";
        return false;
    }
    const auto group = std::dynamic_pointer_cast<MessageGroup>(message);
    MessagePacket packet;
    // As XLinkOut: a group packet carries only the group's metadata, the parts follow as their own packets
    if(group == nullptr && message->data != nullptr) {
        const auto data = message->data->getData();
        packet.data = span<const std::uint8_t>(data.data(), data.size());
    }
    packet.metadata = StreamMessageParser::serializeMetadata(message);
    if(static_cast<std::uint64_t>(packet.size()) > PEERLINK_MAX_PAYLOAD_SIZE) {
        problem = fmt::format("a message of {} bytes, above the limit of {} bytes", packet.size(), PEERLINK_MAX_PAYLOAD_SIZE);
        return false;
    }
    packets.push_back(std::move(packet));
    if(group != nullptr) {
        for(const auto& part : group->group) {
            if(!toPackets(part.second, packets, problem)) return false;
        }
    }
    return true;
}

XLinkError_t writePackets(streamId_t stream, const std::vector<MessagePacket>& packets) {
    for(const auto& packet : packets) {
        const auto metadataSize = static_cast<int>(packet.metadata.size());
        const auto status = packet.data.empty()
                                ? XLinkWriteData(stream, packet.metadata.data(), metadataSize)
                                : XLinkWriteData2(stream, packet.data.data(), static_cast<int>(packet.data.size()), packet.metadata.data(), metadataSize);
        if(status != X_LINK_SUCCESS) return status;
    }
    return X_LINK_SUCCESS;
}

std::shared_ptr<ADatatype> readMessage(streamId_t stream, std::string& error) {
    StreamPacketDesc packet;
    const auto status = XLinkReadMoveData(stream, &packet);
    if(status != X_LINK_SUCCESS) {
        error = fmt::format("read failed ({})", XLinkErrorToStr(status));
        return nullptr;
    }
    std::shared_ptr<ADatatype> message;
    try {
        message = StreamMessageParser::parseMessage(std::move(packet));
    } catch(const std::exception& ex) {
        error = std::string("cannot parse a message: ") + ex.what();
        return nullptr;
    }
    if(auto group = std::dynamic_pointer_cast<MessageGroup>(message)) {
        for(auto& part : group->group) {
            part.second = readMessage(stream, error);
            if(part.second == nullptr) return nullptr;
        }
    }
    return message;
}

}  // namespace peerlink
}  // namespace dai
