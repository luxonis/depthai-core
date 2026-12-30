#include <condition_variable>
#include <future>
#include <iostream>
#include <numeric>
#include <opencv2/videoio.hpp>

#include "../../../helpers/law_test.hpp"
using namespace std::chrono_literals;
using Closed = dai::MessageQueue::QueueException;

namespace {
struct Event {
    std::mutex mutex;
    std::condition_variable changed;
    bool isSet = false;
    void set(bool on = true) {
        std::lock_guard<std::mutex> lock(mutex);
        isSet = on;
        changed.notify_all();
    }
    void wait() {
        std::unique_lock<std::mutex> lock(mutex);
        changed.wait(lock, [this] { return isSet; });
    }
};
struct Worker : dai::node::CustomThreadedNode<Worker> {  // Runs a function of the test
    Input in{*this, {"in", DEFAULT_GROUP, true, 2}};
    Output out{*this, {"out"}};
    Event stopping;
    bool throwOnStop = false;
    std::function<void(Worker&)> body;
    explicit Worker(std::function<void(Worker&)> body) : body(std::move(body)) {}
    void onStart() override {
        stopping.set(false);
    }
    void run() override {
        body(*this);
    }
    void onStop() override {
        stopping.set();
        if(throwOnStop) throw std::runtime_error("onStop() fails on purpose");
    }
};
struct TempFolder {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / ("life-law-" + std::to_string(std::random_device{}()));
    TempFolder() {
        std::filesystem::create_directories(path);
    }
    ~TempFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
    std::shared_ptr<dai::node::ReplayVideo> replay(dai::Pipeline& p) const {  // Of a short video, again and again
        const auto video = path / "video.avi";
        cv::VideoWriter writer(video.string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30, {64, 48});
        for(int i = 0; i < 4; ++i) writer.write(cv::Mat(48, 64, CV_8UC3, cv::Scalar(i, 0, 0)));
        const auto node = p.create<dai::node::ReplayVideo>();
        node->setRunOnHost(true);
        node->setReplayVideoFile(video);
        node->setLoop(true).setFps(1000);
        return node;
    }
};
}  // namespace

static void passOn(Worker& w) {
    while(w.mainLoop()) w.out.send(w.in.get());
}
static void doNothing(Worker& w) {
    w.stopping.wait();
}
static bool stopHasBegun(const dai::Pipeline& p) {  // stop() first closes the input queue, here the last node
    const auto feeder = std::dynamic_pointer_cast<dai::ThreadedNode>(p.getAllNodes().back());
    return soon([&] { return !feeder->isRunning(); });
}
template <typename T>
static T inTime(std::future<T> result) {  // A thread that hangs would also stop the end of the test
    if(result.wait_for(20s) != std::future_status::ready) std::cerr << "A call does not return" << std::endl, std::_Exit(1);
    return result.get();
}
static int64_t next(dai::MessageQueue& q) {  // -1: no message comes
    bool timedOut = false;
    const auto m = q.get<dai::Buffer>(20s, timedOut);
    return m ? m->getSequenceNum() : -1;
}
static void sendAll(Worker& w) {
    for(int64_t i = 0; w.mainLoop(); ++i) w.out.send(numbered(i));
}

TEST_CASE("each sequence of start, stop, wait, send, get and tasks obeys the state machine") {
    Rand r(seeds(20));
    enum { BUILT, RUNNING, STOPPED } state = BUILT;
    std::weak_ptr<Worker> alive;
    std::shared_ptr<dai::MessageQueue> out;
    {
        dai::Pipeline p(false);
        const auto a = p.create<Worker>(passOn), b = p.create<Worker>(passOn);
        alive = a;
        a->out.link(b->in);
        const auto in = a->in.createInputQueue();
        out = b->out.createOutputQueue();
        int64_t sent = 0;
        for(int step = 0; step < 12; ++step) {
            const int action = r.integer(0, 6);
            if(action == 0 && state == BUILT) {
                p.start();
                state = RUNNING;
            } else if(action == 0 && state == RUNNING) {
                CHECK_THROWS(p.start());
            } else if(action == 1 && r.integer(0, 2) == 0) {
                p.stop();  // Legal in each state
                if(state == RUNNING) state = STOPPED;
            } else if(action == 2 && state != RUNNING) {
                p.wait();
            } else if(action == 3 && state != STOPPED) {
                int tasks = 0;
                p.addTask([&] { ++tasks; });
                p.processTasks(true);
                CHECK(tasks == 1);
            } else if(action > 3 && state == RUNNING) {
                const int n = r.integer(1, 5);
                for(int i = 0; i < n; ++i) in->send(numbered(sent + i));
                for(int i = 0; i < n; ++i) REQUIRE(next(*out) == sent++);
                CHECK(out->tryGet() == nullptr);
            } else if(action > 3 && state == STOPPED) {
                CHECK_THROWS_AS(in->send(numbered(0)), Closed);
                CHECK_THROWS_AS(out->get(), Closed);
            }
            REQUIRE(p.isRunning() == (state == RUNNING));
            REQUIRE(p.isBuilt() == (state != BUILT));
            if(state != BUILT) {
                CHECK_THROWS_AS(b->out.createOutputQueue(), std::runtime_error);
                CHECK_THROWS_AS(a->in.createInputQueue(), std::runtime_error);
                CHECK_THROWS(p.remove(a));
            }
        }
    }
    CHECK(alive.expired());  // The destructor ends the pipeline in each state
    CHECK(out->isClosed() == (state != BUILT));
}

TEST_CASE("the input queue of a node keeps its limit and its policy, and gives its content to the node at the start") {
    const bool blocking = GENERATE(false, true);
    dai::Pipeline p(false);
    const auto node = p.create<Worker>(passOn);
    const auto in = node->in.createInputQueue(2, blocking);
    const auto out = node->out.createOutputQueue(10);
    std::vector<int64_t> expected;
    for(int i = 0; i < 5; ++i)
        if(in->trySend(numbered(i))) expected.push_back(i);
    REQUIRE(expected.size() == (blocking ? 2 : 5));
    expected.erase(expected.begin(), expected.end() - 2);  // Non-blocking: the oldest messages are dropped
    p.start();
    for(const auto id : expected) REQUIRE(next(*out) == id);
}

namespace {
struct LastNode : Worker {  // Is stopped last
    std::atomic<bool> returned{false}, early{false}, ended{false};
    LastNode() : Worker(doNothing) {}
    void stop() override {
        Worker::stop();
        early = soon([this] { return returned.load(); }, 10ms);  // All threads of the nodes end now, but the stop is not complete
        ended = true;
    }
};
}  // namespace

TEST_CASE("run() returns after the stop is complete, for each way to stop from inside of the pipeline, and nothing keeps the pipeline") {
    using Body = std::function<void(Worker&)>;
    const std::map<std::string, Body> bodies{{"nothing", doNothing},
                                             {"node",
                                              [](Worker& w) {
                                                  w.getParentPipeline().addTask([&w] { w.stopping.wait(); });
                                                  w.stopPipeline();
                                                  w.stopping.wait();
                                              }},
                                             {"task",
                                              [](Worker& w) {
                                                  w.getParentPipeline().addTask([&w] { w.stopPipeline(), w.stopping.wait(); });
                                                  w.stopping.wait();
                                              }},
                                             {"stop() on the thread of a node",
                                              [](Worker& w) {
                                                  w.getParentPipeline().stop();
                                                  w.stopping.wait();
                                              }},
                                             {"exception", [](Worker&) { throw std::logic_error("run() fails on purpose"); }}};
    const std::string first = GENERATE("nothing", "node", "task", "stop() on the thread of a node", "exception"),
                      second = GENERATE("nothing", "node", "exception");
    const bool throwOnStop = GENERATE(false, true);
    CAPTURE(first, second, throwOnStop);
    std::weak_ptr<LastNode> alive;
    {
        dai::Pipeline p(false);
        const auto a = p.create<Worker>(bodies.at(first)), b = p.create<Worker>(bodies.at(second));
        a->throwOnStop = throwOnStop;
        const auto last = std::make_shared<LastNode>();
        p.add(last);
        alive = last;
        std::future<void> user;
        if(first == "nothing") user = std::async(std::launch::async, [&] { soon([&] { return p.isRunning() || last->ended; }), p.stop(); });
        p.run();
        last->returned = true;
        if(user.valid()) user.get();  // run() does not wait for the stop() of another thread
        CHECK_FALSE(p.isRunning());
        CHECK(last->ended);
        if(first != "nothing") CHECK_FALSE(last->early);
    }
    CHECK(alive.expired());
}

TEST_CASE("stop() releases each sender that waits on a full queue, and does not change the queue") {
    const auto [graph, cap] = GENERATE(table<std::string, unsigned>({{"node to queue", 1},
                                                                     {"node to queue", 4},
                                                                     {"node to node", 4},
                                                                     {"node to node to node", 1},
                                                                     {"input queue to node", 2},
                                                                     {"ReplayVideo to queue", 1}}));
    CAPTURE(graph, cap);
    dai::Pipeline p(false);
    std::shared_ptr<dai::InputQueue> input;
    Event started;  // The input queue runs
    const auto source = p.create<Worker>(sendAll), pass = p.create<Worker>(passOn), idle = p.create<Worker>([&](Worker& w) {
        if(!input) return doNothing(w);
        started.wait();
        stopHasBegun(p);
        while(true) w.in.get();
    });
    idle->in.setMaxSize(cap);
    std::shared_ptr<dai::MessageQueue> queue;
    const TempFolder folder;
    if(graph == "node to queue") queue = source->out.createOutputQueue(cap, true);
    if(graph == "node to node") source->out.link(idle->in);
    if(graph == "node to node to node") source->out.link(pass->in), pass->out.link(idle->in);
    if(graph == "input queue to node") input = idle->in.createInputQueue(cap, true);
    if(graph == "ReplayVideo to queue") queue = folder.replay(p)->out.createOutputQueue(cap, true);
    auto& full = queue ? *queue : idle->in;
    const auto isFull = [](const dai::MessageQueue& q) { return soon([&] { return q.getSize() == q.getMaxSize(); }); };
    p.start();
    started.set();
    std::future<void> user;
    if(input)
        user = std::async(std::launch::async, [&] {
            while(true) input->send(numbered(0));
        });
    CHECK(isFull(full));
    if(!input && !queue)
        for(int64_t i = 0; i < 10; ++i) CHECK(next(full) == i);
    CHECK(isFull(full));
    if(graph == "node to node to node") CHECK(isFull(pass->in));

    inTime(std::async(std::launch::async, [&] { p.stop(); }));
    if(input) CHECK_THROWS_AS(inTime(std::move(user)), Closed);
    p.wait();
    CHECK_FALSE(p.isRunning());
    CHECK(full.isClosed());
    CHECK(full.getMaxSize() == cap);
    CHECK_THROWS_AS(full.tryGet(), Closed);
    CHECK_THROWS_AS(full.send(numbered(0)), Closed);
}

TEST_CASE("each message that was sent to an input queue before stop() reaches the node, in order") {
    const int count = GENERATE(0, 1, 50);
    dai::Pipeline p(false);
    const auto idle = p.create<Worker>(doNothing);
    idle->in.setMaxSize(100);
    std::vector<int64_t> got, expected(static_cast<size_t>(count), 0);
    std::iota(expected.begin(), expected.end(), 0);
    idle->in.addCallback([&](const std::shared_ptr<dai::ADatatype>& m) { got.push_back(std::static_pointer_cast<dai::Buffer>(m)->getSequenceNum()); });
    const auto input = idle->in.createInputQueue(100);
    p.start();
    for(const auto id : expected) input->send(numbered(id));
    p.stop();
    CHECK(got == expected);
    CHECK(idle->in.getSize() == unsigned(count));
}

TEST_CASE("a start command that waits behind a stop command begins no new recording when the pipeline stops") {
    dai::Pipeline p(false);
    const auto record = p.create<dai::node::RecordVideo>();
    const TempFolder folder;
    record->setRunOnHost(true);
    record->setFormat(dai::RecordFormat::RAW_FRAMES)
        .setOutputDirectory(folder.path / "record")
        .setRecordingName("rec")
        .setStreamName("cam")
        .setWaitForTrigger(true);
    for(const auto& command : {dai::RecordControl::start(), dai::RecordControl::stop(), dai::RecordControl::start()}) record->inputControl.send(command);
    const auto status = record->status.createOutputQueue(1, true);
    p.start();
    const auto isStopped = [&] {
        const auto s = record->getStatus();
        return s && s->state == dai::RecordStatus::State::STOPPED && s->segment == 0;
    };
    CHECK(soon(isStopped));  // STARTED fills the queue, so the node waits with STOPPED
    p.stop();
    p.wait();
    CHECK(isStopped());
}

TEST_CASE("processTasks runs each task one time and in order, and waits for a task only when it must and only as long as it may") {
    dai::Pipeline p(false);
    std::vector<int> ran;
    for(const auto& [wait, timeout] : {std::pair(false, -1.), {true, 0.}, {true, 0.02}}) {
        const auto start = std::chrono::steady_clock::now();
        p.processTasks(wait, timeout);  // There is no task. Without a limit and without a task, only a call that does not wait returns
        if(wait) CHECK(std::chrono::steady_clock::now() - start >= std::chrono::duration<double>(timeout));
        ran.clear();
        for(int i = 0; i < 3; ++i) p.addTask([&ran, i] { ran.push_back(i); });
        p.addTask([&] { p.addTask([&] { ran.push_back(3); }); });
        p.processTasks(wait, timeout);
        CHECK(ran == std::vector<int>{0, 1, 2, 3});
    }
    const auto other = std::async(std::launch::async, [&] { p.addTask([&] { ran.push_back(4); }); });
    p.processTasks(true, -1);
    other.wait();
    CHECK(ran.back() == 4);
}

namespace {
struct Stages : Worker {
    std::string calls;
    using Worker::Worker;
    void buildStage1() override {
        calls += "b";
    }
    void postBuildStage() override {
        calls += "p";
    }
    void onStart() override {
        Worker::onStart();
        calls += "s";
    }
};
}  // namespace
TEST_CASE("a pipeline without queues can start again without wait(), builds only one time, and stops each time that a node asks for it") {
    dai::Pipeline p(false);
    const auto a = std::make_shared<Stages>([](Worker& w) { w.stopPipeline(), w.stopping.wait(); }), b = std::make_shared<Stages>(doNothing);
    p.add(a), p.add(b);
    std::string expected = "b";
    for(int round = 0; round < 3; ++round) {
        p.start();
        expected += "ps";
        CHECK(soon([&] { return !p.isRunning(); }));
        CHECK((a->calls == expected && b->calls == expected));
    }
    p.run();
    CHECK((a->calls == expected + "ps" && !p.isRunning()));
}

TEST_CASE(
    "a node that calls stop() during another stop() still gets the messages that were sent before, and a node that closed its input does not break stop()") {
    const bool closes = GENERATE(false, true);
    dai::Pipeline p(false);
    std::vector<int64_t> got;
    Event sent;
    const auto node = p.create<Worker>([&](Worker& w) {
        if(closes) w.in.close();
        sent.wait();
        stopHasBegun(p);
        p.stop();
        while(w.mainLoop()) got.push_back(w.in.get<dai::Buffer>()->getSequenceNum());
    });
    node->in.setMaxSize(1);
    const auto input = node->in.createInputQueue(10, true);
    p.start();
    CHECK(soon([&] { return node->in.isClosed() == closes; }));
    for(int i = 0; i < 6; ++i) input->trySend(numbered(i));
    sent.set();
    CHECK_NOTHROW(p.stop());
    p.wait();
    if(!closes) CHECK(got.size() >= 5);  // The last one can stay in the input
    for(size_t i = 0; i < got.size(); ++i) CHECK(got[i] == int64_t(i));
}

TEST_CASE("the callback of a queue can stop a pipeline with a replay, also on the thread of the replay") {
    const TempFolder folder;
    dai::Pipeline p(false);
    int frames = 0, stops = 0;
    folder.replay(p)->out.createOutputQueue()->addCallback([&] {
        if(++frames == 2) p.stop(), ++stops;
    });
    p.start();
    p.wait();
    CHECK((stops == 1 && !p.isRunning()));
}

TEST_CASE("stop() does not wait for the end of run(), but the next start() and wait() do") {
    dai::Pipeline p(false);
    Event release;
    std::atomic<int> active{0}, ended{0};
    p.create<Worker>([&](Worker&) {
        ++active;
        release.wait();
        --active, ++ended;
    });
    p.start();
    p.stop();  // A hang when it waits
    auto again = std::async(std::launch::async, [&] { p.start(); });
    CHECK_FALSE(soon([&] { return active == 2; }, 20ms));
    release.set();
    again.get();
    CHECK(p.isRunning());
    p.stop();
    p.wait();
    CHECK(ended == 2);
}
