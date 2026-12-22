#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "depthai/pipeline/DropGroup.hpp"
#include "depthai/pipeline/MessageQueue.hpp"

namespace dai {

namespace drop_rpc {
enum Method : uint16_t {
    READY = 32,  // a part -> the host's collector: it has the set
    SKIP = 33,   // a part -> the collector: it lost the set
    GO = 34,     // the collector -> each part
    DROP = 35,   // the collector -> each part
    DOWN = 36,   // across a bridge: the receiving end will not get the slot
    UP = 37      // across a bridge: nobody at the receiving end wants the slot
};
#pragma pack(push, 1)
struct Call {
    int64_t id;  // the group, or for DOWN and UP the device node of the bridge
    int64_t slotNs;
    int64_t toleranceNs;
};
#pragma pack(pop)
}  // namespace drop_rpc

class DropGroups {  // The drop state of one place (the host or a device): its drop group inputs, and its nodes for the walk that drops frames nobody wants
   public:
    using Send = std::function<void(uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs)>;
    struct Member {
        MessageQueue* queue = nullptr;
        DropGroup group;
    };
    struct Node {
        std::vector<MessageQueue*> inputs;
        std::vector<MessageQueue*> consumers;  // what its outputs feed; a queue that is no node's input (a user queue) always wants frames
        int64_t bridge = -1;                   // a link to another place: the id of its device node, which DOWN and UP name
        bool sends = false;                    // the bridge takes frames to the other place
    };

    static std::shared_ptr<DropGroups> attach(const std::vector<Member>& members, const std::vector<Node>& nodes, Send post);
    static void detach(MessageQueue& queue);

    DropGroups(const std::vector<Member>& members, const std::vector<Node>& nodes, Send post);
    ~DropGroups() = default;
    DropGroups(const DropGroups&) = delete;
    DropGroups& operator=(const DropGroups&) = delete;
    DropGroups(DropGroups&&) = delete;
    DropGroups& operator=(DropGroups&&) = delete;

    std::optional<bool> send(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout);  // none: as usual
    void refused(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg);        // a queue did not take a frame
    void receive(uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs);  // GO, DROP, DOWN or UP from another place
    void wake();                                                                     // a member was popped or closed

    static void setDeviceLink(Send post);  // device firmware: how it reaches the host
    static Send getDeviceLink();
    static void setDeviceGroups(const std::shared_ptr<DropGroups>& groups);
    static void receiveOnDevice(uint16_t method, int64_t id, int64_t slotNs, int64_t toleranceNs);

   private:
    static constexpr int64_t NO_SLOT = std::numeric_limits<int64_t>::min();
    static constexpr size_t NO_NODE = std::numeric_limits<size_t>::max();
    using Clock = std::chrono::steady_clock;
    enum class Way { DOWN, UP };                            // DOWN: the input will not get the slot; UP: nobody wants what its node makes of the slot
    struct Ring {                                           // the last slots something was decided for
        std::array<std::pair<int64_t, int64_t>, 16> slots;  // slot, tolerance
        size_t next = 0;
        Ring();
        bool has(int64_t slot) const;
        void add(int64_t slot, int64_t tolerance);
    };
    struct Held {
        int64_t slot;
        std::shared_ptr<ADatatype> msg;
        Clock::time_point since;
    };
    struct Part;
    struct Input {
        MessageQueue* queue = nullptr;
        Part* part = nullptr;  // none: it is only on the walk
        size_t node = NO_NODE;
        std::vector<size_t> sources;  // the nodes that feed it
        std::deque<Held> held;
        int64_t last = NO_SLOT;  // newest timestamp received
        Ring skipped;            // only on the walk: the slots it drops
    };
    struct WalkNode {
        std::vector<Input*> inputs;
        std::vector<Input*> consumers;
        bool alwaysWanted = false;
        size_t linked = 0;  // inputs that something feeds
        int64_t bridge = -1;
        bool sends = false;
        Ring crossed;  // the slots that DOWN or UP took across, either way
    };
    struct Part {
        DropGroup group;
        std::vector<Input*> inputs;
        int64_t inFlight = NO_SLOT;  // spread: READY sent, waiting for GO or DROP
        Clock::time_point inFlightSince;
        int64_t released = NO_SLOT;
        Ring dropped;
        Clock::time_point lastWarning;
    };
    struct Outgoing {
        uint16_t method;
        int64_t id;
        int64_t slotNs;
        int64_t toleranceNs;
    };
    struct Set {  // the oldest slot that a part holds frames of
        int64_t slot = NO_SLOT;
        bool complete = true;
        bool lost = false;  // an input that misses its frame is already past the slot
        Clock::time_point since = Clock::time_point::max();
    };

    Input& inputFor(MessageQueue* queue);
    static bool hasSpace(const Input& in);
    std::optional<bool> admit(Input& in, int64_t slot);  // a frame for an input that is only on the walk
    bool hold(
        Input& in, int64_t slot, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout, std::unique_lock<std::mutex>& lock);
    static bool holdsSlot(const Input& in, int64_t slot, int64_t tolerance);  // its oldest held frame is of the slot
    static Set oldestSet(const Part& part);
    std::optional<Clock::time_point> process(Part& part);
    void applyDecision(int64_t group, int64_t slot, bool go);                       // GO or DROP from the host
    void continueWalk(int64_t bridge, int64_t slot, int64_t tolerance, bool down);  // DOWN or UP from another place
    void release(Part& part, int64_t slot);
    void skip(Part& part, int64_t slot, bool tellCollector);
    void lose(Input& in, int64_t slot, int64_t tolerance, Way way);
    void walkOn(Input& in, int64_t slot, int64_t tolerance, Way way);
    static bool wanted(const WalkNode& node, int64_t slot);
    void cross(WalkNode& node, uint16_t method, int64_t slot, int64_t tolerance);
    static void warn(Part& part, const std::string& message);
    void flush(std::unique_lock<std::mutex>& lock);

    std::mutex mtx;
    std::condition_variable spaceFreed;
    std::vector<std::unique_ptr<Input>> inputs;
    std::unordered_map<MessageQueue*, Input*> byQueue;
    std::vector<WalkNode> nodes;
    std::vector<std::unique_ptr<Part>> parts;
    std::vector<Outgoing> outbox;
    std::vector<std::pair<MessageQueue*, std::shared_ptr<ADatatype>>> callbacksDue;
    Send post;
};

class DropCollector {  // Host: decides GO or DROP for each set of a spread group once every place has reported it
   public:
    using Answer = std::function<void(size_t place, uint16_t method, int32_t group, int64_t slotNs)>;
    struct Group {
        DropGroup group;
        std::vector<size_t> places;
    };

    DropCollector(const std::vector<Group>& groups, Answer answer);
    ~DropCollector();
    DropCollector(const DropCollector&) = delete;
    DropCollector& operator=(const DropCollector&) = delete;
    DropCollector(DropCollector&&) = delete;
    DropCollector& operator=(DropCollector&&) = delete;

    void ready(size_t place, int32_t group, int64_t slotNs);
    void skip(int32_t group, int64_t slotNs);
    void stop();  // ends the timeouts: the pipeline stops

   private:
    using Clock = std::chrono::steady_clock;
    struct Open {
        int64_t slot = 0;
        uint64_t ready = 0;
        Clock::time_point since;
    };
    struct State {
        Group config;
        uint64_t allPlaces = 0;
        std::deque<Open> open;
        std::deque<std::pair<int64_t, bool>> decided;
        Clock::time_point lastWarning;
    };
    struct Outgoing {
        size_t place;
        uint16_t method;
        int32_t group;
        int64_t slotNs;
    };

    State* find(int32_t group);
    static void decide(State& state, int64_t slot, bool go, std::vector<Outgoing>& out);
    void send(const std::vector<Outgoing>& out);
    void expireOpenSlots();

    std::mutex mtx;
    std::condition_variable wakeUp;
    bool stopping = false;
    std::vector<State> states;
    Answer answer;
    std::thread timeouts;
};

}  // namespace dai
