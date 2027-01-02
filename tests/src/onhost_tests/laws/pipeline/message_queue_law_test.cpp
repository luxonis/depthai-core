#include <deque>
#include <fstream>
#include <future>
#ifdef __linux__
    #include <sys/syscall.h>
    #include <unistd.h>
#endif

#include "../../../helpers/law_test.hpp"
#include "depthai/utility/PipelineEventDispatcher.hpp"
using namespace std::chrono_literals;
using dai::MessageQueue;
using dai::PipelineEvent;
using Closed = MessageQueue::QueueException;
using Msg = std::shared_ptr<dai::ADatatype>;
using Interval = PipelineEvent::Interval;
using Status = PipelineEvent::Status;
using Event = std::tuple<Interval, Status, std::optional<uint32_t>>;

namespace {
struct Debugged : dai::node::CustomThreadedNode<Debugged> {
    dai::utility::PipelineEventDispatcherInterface* dispatcher() {
        return pipelineEventDispatcher.get();
    }
    void run() override {}
};

struct Run {
    Rand r;
    Debugged& node;
    MessageQueue& got;
    unsigned cap = static_cast<unsigned>(r.integer(0, 4));
    bool blocking = r.integer(0, 1) == 1, timedOut = false;
    MessageQueue q{"q", cap, blocking, node.dispatcher()};
    std::vector<Event> events;
    std::deque<Msg> model;
    std::map<int, std::vector<Msg>> expected, calls;
    std::set<int> registered;
    Msg last;

    Run(unsigned seed, Debugged& node, MessageQueue& got) : r(seed), node(node), got(got) {}
    Msg pop() {
        const Msg m = model.empty() ? nullptr : model.front();
        if(m) model.pop_front();
        return m;
    }
    std::vector<Msg> popAll() {
        const std::vector<Msg> all(model.begin(), model.end());
        model.clear();
        return all;
    }
    void send() {
        last = r.integer(0, 3) == 0 ? std::make_shared<dai::ImgFrame>() : numbered(0);
        for(int id : registered) expected[id].push_back(last);
        const bool full = blocking && cap > 0 && model.size() >= cap;
        const int form = r.integer(full ? 1 : 0, 2);
        if(form == 0) q.send(last);
        if(form == 1) REQUIRE(q.send(last, 0ms) == !full);
        if(form == 2) REQUIRE(q.trySend(last) == !full);
        if(full) {
            events = {{Interval::NONE, Status::BLOCKED, static_cast<uint32_t>(model.size())},
                      {Interval::NONE, Status::CANCELLED, static_cast<uint32_t>(model.size())}};
            return;
        }
        while(!model.empty() && model.size() >= cap) model.pop_front();
        if(cap == 0) return;
        model.push_back(last);
        events = {{Interval::NONE, Status::SUCCESS, static_cast<uint32_t>(model.size())}};
    }
    void read() {
        const auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(model.empty() ? nullptr : model.front());
        const bool empty = model.empty();
        REQUIRE(q.front() == (empty ? nullptr : model.front()));
        REQUIRE(q.has() == !empty);
        REQUIRE(q.front<dai::ImgFrame>() == frame);
        REQUIRE(q.has<dai::ImgFrame>() == (frame != nullptr));
        const int form = r.integer(0, empty ? 4 : 6);
        if(form == 0) REQUIRE(q.tryGet() == pop());
        if(form == 1) REQUIRE(q.get(0ms, timedOut) == pop());
        if(form == 2) REQUIRE(q.tryGetAll() == popAll());
        if(form == 3) REQUIRE(q.getAll(0ms, timedOut) == popAll());
        if(form == 1 || form == 3) REQUIRE(timedOut == empty);
        if(form == 4) {
            REQUIRE(q.tryGet<dai::ImgFrame>() == frame);
            pop();
        }
        if(form == 5) REQUIRE(q.get() == pop());
        if(form == 6) REQUIRE(q.getAll() == popAll());
        const bool success = form == 4 ? frame != nullptr : !empty;
        events = {{Interval::START, Status::SUCCESS, std::nullopt},
                  {Interval::END, success ? Status::SUCCESS : Status::CANCELLED, static_cast<uint32_t>(model.size())}};
    }
    void change() {
        const int form = r.integer(0, 5), id = static_cast<int>(expected.size()), any = r.integer(0, id);
        if(form == 0) q.setMaxSize(cap = static_cast<unsigned>(r.integer(0, 4)));
        if(form == 1) q.setBlocking(blocking = !blocking);
        if(form == 2) REQUIRE(q.removeCallback(any) == (registered.erase(any) == 1));
        if(form < 3) return;
        if(form == 3) REQUIRE(q.addCallback([this, id](const std::string& name, const Msg& m) { calls[id].push_back(name == "q" ? m : nullptr); }) == id);
        if(form == 4) REQUIRE(q.addCallback([this, id](const Msg& m) { calls[id].push_back(m); }) == id);
        if(form == 5) REQUIRE(q.addCallback([this, id] { calls[id].push_back(last); }) == id);
        registered.insert(id);
        expected[id] = calls[id] = {};
    }
    void compare() {
        REQUIRE(q.getSize() == model.size());
        REQUIRE((q.isFull() != 0) == (model.size() >= cap));
        REQUIRE(calls == expected);
        for(const auto& event : std::exchange(events, {})) {
            const auto e = got.tryGet<PipelineEvent>();
            REQUIRE(e != nullptr);
            REQUIRE((e->nodeId == node.id && e->type == PipelineEvent::Type::INPUT && e->source == "q"));
            REQUIRE((Event{e->interval, e->status, e->queueSize} == event));
        }
        REQUIRE(got.getSize() == 0);
    }
};
}  // namespace

TEST_CASE("a message queue acts as a deque with a limit, each send calls each callback one time, and closed is final") {
    Rand r(seeds(20));
    dai::Pipeline p(false);
    const auto node = p.create<Debugged>();
    const auto got = node->pipelineEventOutput.createOutputQueue();
    for(int n = 0; n < 5; ++n) {
        Run run(static_cast<unsigned>(r.g()), *node, *got);
        const int putWeight = run.r.integer(1, 9);
        for(int step = 0; step < 90; ++step) {
            if(run.r.integer(0, 4) == 0) run.change();
            run.r.integer(0, 9) < putWeight ? run.send() : run.read();
            run.compare();
        }

        auto& q = run.q;
        CHECK_THROWS_AS(q.send(nullptr), std::invalid_argument);
        CHECK_THROWS_AS(q.trySend(nullptr), std::invalid_argument);
        CHECK_FALSE(q.isClosed());
        q.close();
        q.close();
        CHECK(q.isClosed());
        CHECK_THROWS_AS(q.send(numbered(0)), Closed);
        CHECK_THROWS_AS(q.send(numbered(0), 0ms), Closed);
        CHECK_THROWS_AS(q.trySend(numbered(0)), Closed);
        CHECK_THROWS_AS(q.has(), Closed);
        CHECK_THROWS_AS(q.has<dai::Buffer>(), Closed);
        CHECK_THROWS_AS(q.front(), Closed);
        CHECK_THROWS_AS(q.tryGet(), Closed);
        CHECK_THROWS_AS(q.get(), Closed);
        CHECK_THROWS_AS(q.get(0ms, run.timedOut), Closed);
        CHECK_THROWS_AS(q.tryGetAll(), Closed);
        CHECK_THROWS_AS(q.getAll(), Closed);
        CHECK_THROWS_AS(q.getAll(0ms, run.timedOut), Closed);
        got->tryGetAll();
        run.compare();
    }
}

TEST_CASE("a callback can remove another callback and close the queue: the send is then an exception") {
    for(const bool timed : {false, true}) {
        MessageQueue q(4, true);
        int ids[2], calls = 0;
        for(int i : {0, 1}) ids[i] = q.addCallback([&, i] { ++calls, q.removeCallback(ids[1 - i]), q.close(); });
        CHECK_THROWS_AS(timed ? void(q.send(numbered(1), 1ms)) : q.send(numbered(1)), Closed);
        CHECK(calls == 1);
    }
}

TEST_CASE("no message is lost, doubled or out of order, for each number of producers and consumers") {
    const int producers = GENERATE(1, 8), consumers = GENERATE(1, 4), count = 400 / producers;
    const unsigned cap = GENERATE(1u, 3u);
    const bool blocking = GENERATE(true, false);
    CAPTURE(producers, consumers, cap, blocking);
    MessageQueue q(cap, blocking);
    std::atomic<int> allCalls{0};
    q.addCallback([&] { ++allCalls; });
    std::array<std::atomic<int>, 8> ownCalls{};
    std::vector<int> callbacks(static_cast<size_t>(producers), 0);
    std::vector<std::vector<int64_t>> got(static_cast<size_t>(consumers), std::vector<int64_t>{});
    std::vector<std::future<void>> senders, readers;
    for(auto& ids : got)
        readers.push_back(std::async(std::launch::async, [&] {
            try {
                for(int i = 0;; ++i) {
                    const auto messages = i % 3 == 0 ? q.getAll() : std::vector<Msg>{i % 3 == 1 ? q.get() : q.tryGet()};
                    for(const auto& m : messages)
                        if(m) ids.push_back(std::static_pointer_cast<dai::Buffer>(m)->getSequenceNum());
                }
            } catch(const Closed&) {
            }
        }));
    for(int p = 0; p < producers; ++p)
        senders.push_back(std::async(std::launch::async, [&, p] {
            callbacks[static_cast<size_t>(p)] = q.addCallback([&, p] { ++ownCalls[static_cast<size_t>(p)]; });
            for(int i = 0; i < count; ++i) q.send(numbered(1000 * p + i));
        }));
    for(auto& t : senders) t.get();
    CHECK(soon([&] { return q.getSize() == 0; }));
    q.close();
    for(auto& t : readers) t.get();

    std::set<int64_t> all;
    size_t total = 0;
    for(const auto& ids : got) {
        std::vector<int64_t> last(static_cast<size_t>(producers), -1);
        for(const auto id : ids) {
            auto& previous = last[static_cast<size_t>(id / 1000)];
            const auto i = id % 1000;
            if(blocking && consumers == 1) REQUIRE(i == previous + 1);
            REQUIRE(i > previous);
            previous = i;
        }
        total += ids.size();
        all.insert(ids.begin(), ids.end());
    }
    CHECK(all.size() == total);
    if(blocking) CHECK(int(total) == producers * count);
    bool finalMessage = false;
    for(int p = 0; p < producers; ++p) finalMessage |= all.count(1000 * p + count - 1) == 1;
    CHECK(finalMessage);
    CHECK(allCalls == producers * count);
    for(int p = 0; p < producers; ++p) CHECK(ownCalls[size_t(p)] >= count);
    CHECK(int(std::set<int>(callbacks.begin(), callbacks.end()).size()) == producers);
}

namespace {
struct Call {
    std::string name;
    std::function<void(MessageQueue&)> call;
};
}  // namespace

TEST_CASE("a send on a full blocking queue returns only after there is space") {
    static bool timedOut;
    const auto release = GENERATE(Call{"get", [](auto& q) { q.get(); }},
                                  Call{"tryGet", [](auto& q) { q.tryGet(); }},
                                  Call{"get with a timeout", [](auto& q) { q.get(1h, timedOut); }},
                                  Call{"getAll", [](auto& q) { q.getAll(); }},
                                  Call{"tryGetAll", [](auto& q) { q.tryGetAll(); }},
                                  Call{"getAll with a timeout", [](auto& q) { q.getAll(1h, timedOut); }});
    const bool endless = GENERATE(false, true);
    CAPTURE(release.name, endless);
    dai::Pipeline p(false);
    const auto node = p.create<Debugged>();
    const auto events = node->pipelineEventOutput.createOutputQueue();
    MessageQueue q("q", 1, true, node->dispatcher());
    q.send(numbered(0));
    const auto next = [&] {
        const auto event = events->get<PipelineEvent>(20s, timedOut);
        if(!event) q.close();
        return event ? event->status : Status::CANCELLED;
    };
    REQUIRE(next() == Status::SUCCESS);
    std::atomic<bool> released{false};
    auto sender = std::async(std::launch::async, [&] {
        endless ? q.send(numbered(1)) : void(q.send(numbered(1), 1h));
        return released.load();
    });
    REQUIRE(next() == Status::BLOCKED);
    CHECK(q.getSize() == 1);
    released = true;
    release.call(q);
    const bool returned = sender.wait_for(20s) == std::future_status::ready;
    if(!returned) q.close();
    REQUIRE(returned);
    CHECK(sender.get());
    CHECK(drain(q) == std::vector<int64_t>{1});
}

#ifdef __linux__
static long threadId() {
    return syscall(SYS_gettid);
}
// All threads are asleep at one moment. The only other thread is here and holds no lock, so each of them is in the wait of the queue
static bool sleepTogether(const std::vector<std::atomic<long>>& threads) {
    std::array<std::string, 2> switches;
    for(auto& look : switches) {
        for(const auto& thread : threads) {
            std::ifstream file("/proc/self/task/" + std::to_string(thread) + "/status");
            bool asleep = false;
            for(std::string line; std::getline(file, line);) {
                if(line.rfind("State:", 0) == 0) asleep = line.find("sleeping") != std::string::npos;
                if(line.find("ctxt_switches") != std::string::npos) look += line;
            }
            if(!asleep) return false;
        }
    }
    return switches[0] == switches[1];
}
#else
static long threadId() {
    return 1;
}
static bool sleepTogether(const std::vector<std::atomic<long>>&) {
    return true;
}
#endif
TEST_CASE("close() ends each waiting call") {
    static std::atomic<int> found;
    static const auto message = numbered(1);
    const auto wait = GENERATE(Call{"get", [](auto& q) { q.get(); }},
                               Call{"get with a timeout",
                                    [](auto& q) {
                                        bool timedOut;
                                        q.get(1h, timedOut);
                                    }},
                               Call{"getAll", [](auto& q) { q.getAll(); }},
                               Call{"getAll with a timeout",
                                    [](auto& q) {
                                        bool timedOut;
                                        q.getAll(1h, timedOut);
                                    }},
                               Call{"send", [](auto& q) { q.send(message); }},
                               Call{"send with a timeout", [](auto& q) { q.send(message, 1h); }},
                               Call{"waitAny", [](auto& q) { found += MessageQueue::waitAny({q}); }},
                               Call{"waitAny with a timeout", [](auto& q) { found += MessageQueue::waitAny({q}, 1h); }});
    const int waiters = GENERATE(1, 8);
    const bool early = GENERATE(false, true);
    CAPTURE(wait.name, waiters, early);
    const bool full = wait.name.rfind("send", 0) == 0;
    MessageQueue q(1, true);
    if(full) q.send(numbered(0));
    std::atomic<int> errors{0};
    std::vector<std::atomic<long>> ids(static_cast<size_t>(waiters));
    found = 0;
    std::vector<std::future<void>> threads;
    for(int i = 0; i < waiters; ++i)
        threads.push_back(std::async(std::launch::async, [&, &id = ids[static_cast<size_t>(i)]] {
            id = threadId();
            try {
                wait.call(q);
            } catch(const Closed&) {
                ++errors;
            }
        }));
    if(!early) CHECK(soon([&] { return std::count(ids.begin(), ids.end(), 0) == 0 && sleepTogether(ids); }));
    q.close();
    for(auto& t : threads) t.get();
    if(wait.name == "get" || wait.name == "get with a timeout" || wait.name == "getAll" || wait.name == "send") CHECK(errors == waiters);
    CHECK(found == 0);
    CHECK(q.getSize() == unsigned(full));
}

TEST_CASE("a timeout is not shorter than its value") {
    bool timedOut = false;
    MessageQueue q(1, true);
    const auto takes10ms = [](const std::function<void()>& call) {
        const auto start = std::chrono::steady_clock::now();
        call();
        return std::chrono::steady_clock::now() - start >= 10ms;
    };
    CHECK(takes10ms([&] { CHECK((q.get(10ms, timedOut) == nullptr && timedOut)); }));
    timedOut = false;
    CHECK(takes10ms([&] { CHECK((q.getAll(10ms, timedOut).empty() && timedOut)); }));
    CHECK(takes10ms([&] { CHECK_FALSE(MessageQueue::waitAny({q}, 10ms)); }));
    q.send(numbered(0));
    CHECK(takes10ms([&] { CHECK_FALSE(q.send(numbered(1), 10ms)); }));
    CHECK(drain(q) == std::vector<int64_t>{0});
}

TEST_CASE("waitAny is true if and only if an open queue has a message, and getAny takes the first message of each queue that has one") {
    enum State { EMPTY, FILLED, CLOSED, CLOSED_WITH_MESSAGES };
    const int count = GENERATE(1, 2, 3), code = GENERATE_COPY(range(0, 1 << (2 * count)));
    std::deque<MessageQueue> queues;
    std::vector<std::reference_wrapper<MessageQueue>> refs;
    std::unordered_map<std::string, MessageQueue&> named;
    std::map<std::string, int64_t> fronts, got;
    std::vector<unsigned> sizes, after;
    int closed = 0;
    for(int i = 0; i < count; ++i) {
        const auto state = State(code >> (2 * i) & 3);
        auto& q = queues.emplace_back(4);
        const auto name = std::to_string(i);
        if(state == FILLED || state == CLOSED_WITH_MESSAGES)
            for(int n = 0; n <= i; ++n) q.send(numbered(10 * i + n));
        sizes.push_back(q.getSize());
        after.push_back(q.getSize() - static_cast<unsigned>(state == FILLED));
        if(state == FILLED) fronts[name] = 10 * i;
        if(state >= CLOSED) q.close(), ++closed;
        refs.emplace_back(q);
        named.emplace(name, q);
    }
    CAPTURE(count, code);
    const auto now = [&] {
        std::vector<unsigned> all;
        for(const auto& q : queues) all.push_back(q.getSize());
        return all;
    };
    CHECK(MessageQueue::waitAny(refs, 0ms) == !fronts.empty());
    if(closed == count || !fronts.empty()) CHECK(MessageQueue::waitAny(refs) == !fronts.empty());
    CHECK(now() == sizes);
    if(closed > 0 && !fronts.empty()) return;
    for(const auto& [name, message] : MessageQueue::getAny(named, 0ms)) got[name] = std::static_pointer_cast<dai::Buffer>(message)->getSequenceNum();
    CHECK(got == fronts);
    CHECK(now() == after);
}

TEST_CASE("the typed getAny gives only the messages of its type") {
    MessageQueue a, b;
    a.send(numbered(1)), b.send(std::make_shared<dai::ImgFrame>());
    const auto images = MessageQueue::getAny<dai::ImgFrame>({{"a", a}, {"b", b}}, 0ms);
    CHECK((images.size() == 1 && images.count("b") == 1));
}

TEST_CASE("waitAny and getAny see each message, also between their check and their wait") {
    MessageQueue a, b, closed;
    closed.close();
    const std::unordered_map<std::string, MessageQueue&> queues{{"a", a}, {"b", b}};
    const int count = 1000;
    std::atomic<int> received{0};
    const auto sender = std::async(std::launch::async, [&] {
        Rand r(0);
        for(int i = 0; i < count; ++i) {
            auto& q = r.integer(0, 1) ? a : b;
            if(i % 3 == 0) q.send(numbered(i));
            if(i % 3 == 1) q.send(numbered(i), 1h);
            if(i % 3 == 2) q.trySend(numbered(i));
            while(received <= i) std::this_thread::yield();
        }
        a.close();
        b.close();
    });
    int wrong = 0;
    for(; received < count; ++received) {
        const int i = received;
        if(i % 4 == 1) wrong += !MessageQueue::waitAny({a, b, closed});
        if(i % 4 == 3) wrong += !MessageQueue::waitAny({a, b, closed}, 1h);
        const auto got = i % 8 < 4 ? MessageQueue::getAny<dai::Buffer>(queues) : MessageQueue::getAny<dai::Buffer>(queues, 1h);
        wrong += got.size() != 1 || got.begin()->second->getSequenceNum() != i;
    }
    sender.wait();
    CHECK(wrong == 0);
}

TEST_CASE("copying and copy-assigning a queue while callbacks change stays consistent and deadlock-free") {
    MessageQueue source("source", 4, false);
    std::atomic<int> permanentCalls{0};
    source.addCallback([&] { ++permanentCalls; });

    std::atomic<bool> stop{false};
    auto mutator = std::async(std::launch::async, [&] {
        int i = 0;
        while(!stop.load(std::memory_order_relaxed)) {
            const auto id = source.addCallback([] {});
            source.trySend(numbered(i++));
            source.removeCallback(id);
        }
    });

    MessageQueue assigned("assigned", 4, false);
    int copiesChecked = 0;
    for(int i = 0; i < 400; ++i) {
        MessageQueue copied(source);
        assigned = source;
        const int before = permanentCalls.load();
        copied.trySend(numbered(i));
        assigned.trySend(numbered(i));
        if(permanentCalls.load() >= before + 2) ++copiesChecked;
    }
    stop.store(true, std::memory_order_relaxed);
    mutator.get();
    CHECK(copiesChecked == 400);

    MessageQueue a("a", 4, false);
    MessageQueue b("b", 4, false);
    a.addCallback([] {});
    b.addCallback([] {});
    auto assignAB = std::async(std::launch::async, [&] {
        for(int i = 0; i < 400; ++i) a = b;
    });
    auto assignBA = std::async(std::launch::async, [&] {
        for(int i = 0; i < 400; ++i) b = a;
    });
    assignAB.get();
    assignBA.get();
}
