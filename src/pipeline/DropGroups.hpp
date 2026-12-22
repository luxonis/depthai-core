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
#include <utility>
#include <vector>

#include "depthai/pipeline/DropGroup.hpp"
#include "depthai/pipeline/MessageQueue.hpp"

namespace dai {

namespace drop_rpc {
enum Method : uint16_t { READY = 32, SKIP = 33, GO = 34, DROP = 35 };  // READY, SKIP: a part -> the host's collector; GO, DROP: the collector -> each part
#pragma pack(push, 1)
struct Slot {
    int32_t group;
    int64_t slotNs;
};
#pragma pack(pop)
}  // namespace drop_rpc

class DropGroups {  // The drop group inputs of one place (the host or a device). A spread group's part asks the host's DropCollector
   public:
    using Send = std::function<void(uint16_t method, int32_t group, int64_t slotNs)>;
    struct Member {
        MessageQueue* queue;
        DropGroup group;
    };

    static std::shared_ptr<DropGroups> attach(const std::vector<Member>& members, Send toCollector);
    static void detach(MessageQueue& queue);

    DropGroups(const std::vector<Member>& members, Send toCollector);
    DropGroups(const DropGroups&) = delete;
    DropGroups& operator=(const DropGroups&) = delete;

    std::optional<bool> send(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg, std::optional<std::chrono::milliseconds> timeout);  // none: not held
    void answer(int32_t group, int64_t slotNs, bool go);
    void wake();  // a member was popped or closed

    static void setDeviceCollector(Send toCollector);  // device firmware: how its parts reach the host's collector
    static Send getDeviceCollector();
    static void setDeviceGroups(const std::shared_ptr<DropGroups>& groups);
    static void answerDeviceGroups(int32_t group, int64_t slotNs, bool go);

   private:
    static constexpr int64_t NO_SLOT = std::numeric_limits<int64_t>::min();
    using Clock = std::chrono::steady_clock;
    struct Held {
        int64_t slot;
        std::shared_ptr<ADatatype> msg;
        Clock::time_point since;
    };
    struct Part;
    struct Input {
        MessageQueue* queue;
        Part* part;
        std::deque<Held> held;
        int64_t last = NO_SLOT;  // newest timestamp received
        std::array<int64_t, 16> skipped;
        size_t nextSkipped = 0;
    };
    struct Part {
        DropGroup group;
        std::vector<Input*> inputs;
        int64_t inFlight = NO_SLOT;  // spread: READY sent, waiting for GO or DROP
        Clock::time_point inFlightSince;
        Clock::time_point lastWarning;
    };
    struct Outgoing {
        uint16_t method;
        int32_t group;
        int64_t slotNs;
    };

    bool hasSpace(const Input& in) const;
    std::optional<Clock::time_point> process(Part& part);
    void release(Part& part, int64_t slot);
    void skip(Part& part, int64_t slot, bool tellCollector);
    bool wasSkipped(const Input& in, int64_t slot) const;
    void warn(Part& part, const std::string& message);
    void flush(std::unique_lock<std::mutex>& lock);

    std::mutex mtx;
    std::condition_variable spaceFreed;
    std::vector<std::unique_ptr<Input>> inputs;
    std::vector<std::unique_ptr<Part>> parts;
    std::vector<Outgoing> outbox;
    std::vector<std::pair<MessageQueue*, std::shared_ptr<ADatatype>>> callbacksDue;
    Send toCollector;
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

    void ready(size_t place, int32_t group, int64_t slotNs);
    void skip(int32_t group, int64_t slotNs);
    void stop();  // ends the timeouts: the pipeline stops

   private:
    using Clock = std::chrono::steady_clock;
    struct Open {
        int64_t slot;
        uint64_t ready;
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
    void decide(State& state, int64_t slot, bool go, std::vector<Outgoing>& out);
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
