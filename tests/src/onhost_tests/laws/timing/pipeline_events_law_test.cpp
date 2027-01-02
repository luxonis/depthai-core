#include <algorithm>
#include <numeric>

#include "../../../helpers/law_test.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
using namespace std::chrono;
using Event = dai::NodeState::DurationEvent;
using TimePoint = steady_clock::time_point;

namespace {
constexpr size_t CALLS = 4;

struct Interval {
    TimePoint before, after;
};
template <typename Function>
void timed(std::vector<Interval>& intervals, Function call) {
    const auto before = steady_clock::now();
    call();
    intervals.push_back({before, steady_clock::now()});
}

struct Caller : dai::node::CustomThreadedNode<Caller> {
    Input go{*this, {"go", DEFAULT_GROUP, true, 1}};
    Input in{*this, {"in", DEFAULT_GROUP, true, 1}};
    Output out{*this, {"out"}};
    bool sends = false;
    std::vector<Interval> loops, calls;
    void run() override {
        for(size_t k = 0; k < CALLS; ++k) {
            timed(loops, [&] { mainLoop(); });
            go.get<dai::Buffer>();
            const auto block = sends ? outputBlockEvent() : inputBlockEvent();
            timed(calls, [&] { sends ? out.send(numbered(0)) : void(in.get<dai::Buffer>()); });
        }
    }
};

struct TryNode : dai::node::CustomThreadedNode<TryNode> {
    Input empty{*this, {"empty", DEFAULT_GROUP, true, 1}};
    Input full{*this, {"full", DEFAULT_GROUP, true, 1}};
    Output out{*this, {"out"}};
    std::vector<bool> results;
    void run() override {
        results.push_back(empty.tryGet<dai::Buffer>() != nullptr);
        results.push_back(out.trySend(numbered(1)));
        results.push_back(out.trySend(numbered(2)));
        results.push_back(full.tryGet<dai::Buffer>() != nullptr);
        const auto work = blockEvent(dai::PipelineEvent::Type::CUSTOM, "work");
    }
};

std::vector<Event> eventsOf(dai::Pipeline& p, const dai::Node& node, const std::string& source, size_t count) {
    std::vector<Event> events;
    soon([&] {
        try {
            events = p.getPipelineState().nodes(node.id).events();
        } catch(const std::runtime_error&) {
            return false;
        }
        events.erase(std::remove_if(events.begin(), events.end(), [&](const Event& e) { return e.startEvent.source != source; }), events.end());
        return events.size() >= count;
    });
    REQUIRE(events.size() == count);
    return events;
}
TimePoint startOf(const Event& e) {
    return e.startEvent.getTimestamp();
}
TimePoint endOf(const Event& e) {
    return startOf(e) + microseconds(e.durationUs);
}
bool isWaiting(dai::Pipeline& p, const Caller& node) {
    auto state = p.getPipelineState().nodes(node.id).detailed();
    return node.sends ? state.outputStates["out"].state == dai::NodeState::OutputQueueState::State::SENDING
                      : state.inputStates["in"].state == dai::NodeState::InputQueueState::State::WAITING;
}
std::string portOf(const Caller& node) {
    return node.sends ? "out" : "in";
}
bool isSummaryOf(const dai::NodeState::DurationStats& stats, const std::vector<Event>& events) {
    std::vector<uint64_t> sorted;
    for(const auto& e : events) sorted.push_back(e.durationUs);
    std::sort(sorted.begin(), sorted.end());
    const auto average = std::accumulate(sorted.begin(), sorted.end(), uint64_t{0}) / CALLS;
    double variance = 0;
    for(const auto d : sorted) variance += std::pow(static_cast<double>(d) - static_cast<double>(average), 2) / CALLS;
    return stats.minMicros == sorted.front() && stats.minMicrosRecent == sorted.front() && stats.maxMicros == sorted.back()
           && stats.maxMicrosRecent == sorted.back() && stats.averageMicrosRecent == average
           && stats.medianMicrosRecent == (sorted[CALLS / 2 - 1] + sorted[CALLS / 2]) / 2
           && std::abs(static_cast<double>(stats.stdDevMicrosRecent) - std::sqrt(variance)) <= 1;
}
}  // namespace

TEST_CASE(
    "the event of a send or a get has the time of the call with its wait, and the statistics are a summary of the events, with none for a port without "
    "events") {
    struct Pair {
        std::shared_ptr<Caller> sender, receiver, waiter, other;
        std::vector<TimePoint> released;
    };
    HostPipeline p;
    p.enablePipelineDebugging();
    std::array<Pair, 2> pairs;
    for(auto& pair : pairs) {
        pair.sender = p.create<Caller>();
        pair.receiver = p.create<Caller>();
        pair.sender->sends = true;
        pair.sender->out.link(pair.receiver->in);
        const bool getWaits = &pair == &pairs[0];
        pair.waiter = getWaits ? pair.receiver : pair.sender;
        pair.other = getWaits ? pair.sender : pair.receiver;
    }
    const auto tryNode = p.create<TryNode>();
    tryNode->out.link(tryNode->full);
    p.start();
    pairs[1].receiver->in.send(numbered(0));
    for(size_t k = 0; k < CALLS; ++k)
        for(auto& pair : pairs) {
            pair.waiter->go.send(numbered(0));
            REQUIRE(soon([&] { return isWaiting(p, *pair.waiter); }));
            pair.released.push_back(steady_clock::now());
            pair.other->go.send(numbered(0));
            for(const auto& node : {pair.waiter, pair.other}) eventsOf(p, *node, portOf(*node), k + 1);
        }

    for(auto& pair : pairs) {
        for(const auto& node : {pair.waiter, pair.other}) node->wait();
        for(const auto& node : {pair.waiter, pair.other}) {
            const auto events = eventsOf(p, *node, portOf(*node), CALLS);
            const auto blocks = eventsOf(p, *node, node->sends ? "sendOutputs" : "getInputs", CALLS);
            const auto loops = eventsOf(p, *node, "_mainLoop", CALLS - 1);
            CAPTURE(portOf(*node), node == pair.waiter);
            for(size_t k = 0; k < CALLS; ++k) {
                CAPTURE(k);
                CHECK(startOf(events[k]) >= node->calls[k].before);
                CHECK(endOf(events[k]) <= node->calls[k].after);
                CHECK(startOf(blocks[k]) <= node->calls[k].before);
                CHECK(endOf(blocks[k]) + 1us >= node->calls[k].after);
                if(node == pair.waiter) {
                    CHECK(startOf(events[k]) <= pair.released[k]);
                    CHECK(endOf(events[k]) + 1us >= pair.other->calls[k].before);
                }
            }
            for(size_t k = 0; k + 1 < CALLS; ++k) {
                CHECK(startOf(loops[k]) >= node->loops[k].before);
                CHECK(startOf(loops[k]) <= node->loops[k].after);
                CHECK(endOf(loops[k]) + 1us >= node->loops[k + 1].before);
                CHECK(endOf(loops[k]) <= node->loops[k + 1].after);
            }
        }
        const auto events = eventsOf(p, *pair.waiter, portOf(*pair.waiter), CALLS);
        CHECK(soon([&] {
            auto state = p.getPipelineState().nodes(pair.waiter->id);
            return isSummaryOf(pair.waiter->sends ? state.outputs("out").timing.durationStats : state.inputs("in").timing.durationStats, events);
        }));
    }
    auto state = p.getPipelineState().nodes(tryNode->id);
    REQUIRE(soon([&] { return state.outputs("out").isValid() && state.inputs("full").isValid(); }));
    CHECK_FALSE(state.inputs("empty").isValid());
    CHECK(state.inputs("empty").timing.fps == 0);
}

TEST_CASE("a try without a result gives no event, and the state of an unknown port or node is an error") {
    HostPipeline p;
    p.enablePipelineDebugging();
    const auto node = p.create<TryNode>();
    node->out.link(node->full);
    p.start();
    eventsOf(p, *node, "work", 1);
    node->wait();
    CHECK(node->results == std::vector<bool>{false, true, false, true});
    eventsOf(p, *node, "empty", 0);
    eventsOf(p, *node, "out", 1);
    eventsOf(p, *node, "full", 1);

    auto view = p.getPipelineState().nodes(node->id);
    const auto state = view.detailed();
    CHECK(state.inputStates.at("empty").state == dai::NodeState::InputQueueState::State::IDLE);
    CHECK_THROWS_AS(view.inputs("out"), std::runtime_error);
    CHECK_THROWS_AS(view.outputs("full"), std::runtime_error);
    CHECK_THROWS_AS(view.otherTimings("full"), std::runtime_error);
    CHECK_THROWS_AS(p.getPipelineState().nodes(1000).events(), std::runtime_error);
}
