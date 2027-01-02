#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <thread>

#include "depthai/depthai.hpp"

namespace {
class SelfStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SelfStopNode> {
   public:
    constexpr static const char* NAME = "SelfStopNode";
    void run() override {
        getParentPipeline().addTask([]() { std::this_thread::sleep_for(std::chrono::milliseconds(100)); });
        stopPipeline();
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class TaskStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, TaskStopNode> {
   public:
    constexpr static const char* NAME = "TaskStopNode";
    void run() override {
        getParentPipeline().addTask([this]() {
            stopPipeline();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        });
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class SlowStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SlowStopNode> {
   public:
    constexpr static const char* NAME = "SlowStopNode";
    std::shared_ptr<std::atomic<bool>> destroyed = std::make_shared<std::atomic<bool>>(false);
    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    void stop() override {
        ThreadedHostNode::stop();
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
    ~SlowStopNode() override {
        *destroyed = true;
    }
};

class ThrowingStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, ThrowingStopNode> {
   public:
    constexpr static const char* NAME = "ThrowingStopNode";
    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    void onStop() override {
        throw std::runtime_error("onStop() fails on purpose");
    }
};

// Its run() throws an exception that is not a std::runtime_error, like pybind11::error_already_set from a Python run()
class LogicErrorNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, LogicErrorNode> {
   public:
    constexpr static const char* NAME = "LogicErrorNode";
    void run() override {
        throw std::logic_error("run() fails on purpose");
    }
};

struct Signal {
    std::mutex mtx;
    std::condition_variable cv;
    bool ready = false;

    void set() {
        {
            std::lock_guard<std::mutex> lock(mtx);
            ready = true;
        }
        cv.notify_all();
    }

    bool waitFor(std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mtx);
        return cv.wait_for(lock, timeout, [this]() { return ready; });
    }
};

class BorrowedPipelineHolderNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, BorrowedPipelineHolderNode> {
   public:
    constexpr static const char* NAME = "BorrowedPipelineHolderNode";
    std::shared_ptr<Signal> holding = std::make_shared<Signal>();
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();
    std::shared_ptr<Signal> allowExit;
    std::shared_ptr<std::atomic<bool>> destroyed = std::make_shared<std::atomic<bool>>(false);

    ~BorrowedPipelineHolderNode() override {
        *destroyed = true;
    }

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        auto pipeline = getParentPipeline();
        holding->set();
        stopSignaled->waitFor(std::chrono::seconds(5));
        if(allowExit) {
            allowExit->waitFor(std::chrono::seconds(5));
        }
        (void)pipeline.isRunning();
    }
};

class ForeignPipelineOwnerNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, ForeignPipelineOwnerNode> {
   public:
    constexpr static const char* NAME = "ForeignPipelineOwnerNode";
    std::shared_ptr<std::atomic<bool>> foreignWasRunning = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> foreignDestroyed = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<Signal> done = std::make_shared<Signal>();
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        {
            dai::Pipeline foreign(false);
            auto holder = foreign.create<BorrowedPipelineHolderNode>();
            auto holding = holder->holding;
            foreignDestroyed = holder->destroyed;
            holder.reset();
            foreign.start();
            holding->waitFor(std::chrono::seconds(5));
            *foreignWasRunning = foreign.isRunning();
        }
        done->set();
        stopPipeline();
        stopSignaled->waitFor(std::chrono::seconds(5));
    }
};

class SlowFinishNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SlowFinishNode> {
   public:
    constexpr static const char* NAME = "SlowFinishNode";
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();
    std::shared_ptr<Signal> allowFinish = std::make_shared<Signal>();
    std::shared_ptr<std::atomic<bool>> finished = std::make_shared<std::atomic<bool>>(false);

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        stopSignaled->waitFor(std::chrono::seconds(5));
        allowFinish->waitFor(std::chrono::seconds(5));
        *finished = true;
    }
};

class PipelineLoopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, PipelineLoopNode> {
   public:
    constexpr static const char* NAME = "PipelineLoopNode";
    void run() override {
        while(getParentPipeline().isRunning()) {
            std::this_thread::yield();
        }
    }
};

class SenderNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SenderNode> {
   public:
    constexpr static const char* NAME = "SenderNode";
    Output out{*this, {"out", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, false}}}}};
    std::shared_ptr<Signal> startSending;
    std::shared_ptr<Signal> sendingStarted;
    void run() override {
        if(startSending) {
            startSending->waitFor(std::chrono::seconds(5));
        }
        if(sendingStarted) {
            sendingStarted->set();
        }
        while(mainLoop()) {
            out.send(std::make_shared<dai::Buffer>());
            std::this_thread::yield();
        }
    }
};

class ReceiverNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, ReceiverNode> {
   public:
    constexpr static const char* NAME = "ReceiverNode";
    Input in{*this, {"in", DEFAULT_GROUP, false, 4, {{{dai::DatatypeEnum::Buffer, false}}}}};
    void run() override {
        while(mainLoop()) {
            in.get();
        }
    }
};

struct SharedMutexState {
    std::mutex mtx;
    Signal holding;
    Signal waiterEntered;
};

class MutexStopperNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, MutexStopperNode> {
   public:
    constexpr static const char* NAME = "MutexStopperNode";
    std::shared_ptr<SharedMutexState> state = std::make_shared<SharedMutexState>();
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        {
            std::lock_guard<std::mutex> lock(state->mtx);
            state->holding.set();
            state->waiterEntered.waitFor(std::chrono::seconds(5));
            getParentPipeline().stop();
        }
        stopSignaled->waitFor(std::chrono::seconds(5));
    }
};

class MutexLoopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, MutexLoopNode> {
   public:
    constexpr static const char* NAME = "MutexLoopNode";
    std::shared_ptr<SharedMutexState> state;
    void run() override {
        state->holding.waitFor(std::chrono::seconds(5));
        state->waiterEntered.set();
        while(mainLoop()) {
            std::lock_guard<std::mutex> lock(state->mtx);
            std::this_thread::yield();
        }
    }
};

class WorkerStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, WorkerStopNode> {
   public:
    constexpr static const char* NAME = "WorkerStopNode";
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        std::thread worker([this]() { stopPipeline(); });
        stopSignaled->waitFor(std::chrono::seconds(5));
        worker.join();
    }
};

struct CrossStopBarrier {
    std::mutex mtx;
    std::condition_variable cv;
    int arrived = 0;
};

class CrossPipelineStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, CrossPipelineStopNode> {
   public:
    constexpr static const char* NAME = "CrossPipelineStopNode";
    dai::Pipeline* other = nullptr;
    std::shared_ptr<CrossStopBarrier> barrier;
    std::shared_ptr<Signal> stopSignaled = std::make_shared<Signal>();

    void onStop() override {
        stopSignaled->set();
    }

    void run() override {
        {
            std::unique_lock<std::mutex> lock(barrier->mtx);
            ++barrier->arrived;
            barrier->cv.notify_all();
            barrier->cv.wait(lock, [this]() { return barrier->arrived == 2 || !isRunning(); });
        }
        other->stop();
        stopSignaled->waitFor(std::chrono::seconds(5));
    }
};

class HoldUntilReleasedNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, HoldUntilReleasedNode> {
   public:
    constexpr static const char* NAME = "HoldUntilReleasedNode";
    std::shared_ptr<Signal> release = std::make_shared<Signal>();
    void run() override {
        release->waitFor(std::chrono::seconds(10));
    }
};

class LastOwnerNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, LastOwnerNode> {
   public:
    constexpr static const char* NAME = "LastOwnerNode";
    std::shared_ptr<std::optional<dai::Pipeline>> owner = std::make_shared<std::optional<dai::Pipeline>>();
    std::shared_ptr<Signal> handed = std::make_shared<Signal>();
    std::shared_ptr<Signal> dropped = std::make_shared<Signal>();
    std::shared_ptr<Signal> destroyed = std::make_shared<Signal>();

    ~LastOwnerNode() override {
        destroyed->set();
    }

    void run() override {
        handed->waitFor(std::chrono::seconds(5));
        owner->reset();
        dropped->set();
        while(mainLoop()) {
            std::this_thread::yield();
        }
    }
};

class StopInBuildNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, StopInBuildNode> {
   public:
    constexpr static const char* NAME = "StopInBuildNode";
    void buildStage1() override {
        getParentPipeline().stop();
    }
    void run() override {
        while(mainLoop()) {
            std::this_thread::yield();
        }
    }
};

class StopInOnStartNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, StopInOnStartNode> {
   public:
    constexpr static const char* NAME = "StopInOnStartNode";
    void onStart() override {
        getParentPipeline().stop();
    }
    void run() override {
        while(mainLoop()) {
            std::this_thread::yield();
        }
    }
};

class StopInOnStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, StopInOnStopNode> {
   public:
    constexpr static const char* NAME = "StopInOnStopNode";
    void onStop() override {
        getParentPipeline().stop();
    }
    void run() override {
        while(mainLoop()) {
            std::this_thread::yield();
        }
    }
};

class DropOwnerInOnStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, DropOwnerInOnStopNode> {
   public:
    constexpr static const char* NAME = "DropOwnerInOnStopNode";
    std::shared_ptr<std::optional<dai::Pipeline>> owner = std::make_shared<std::optional<dai::Pipeline>>();
    std::shared_ptr<Signal> handed = std::make_shared<Signal>();
    std::shared_ptr<Signal> destroyed = std::make_shared<Signal>();

    ~DropOwnerInOnStopNode() override {
        destroyed->set();
    }

    void onStop() override {
        owner->reset();
    }

    void run() override {
        handed->waitFor(std::chrono::seconds(5));
        stopPipeline();
        while(mainLoop()) {
            std::this_thread::yield();
        }
    }
};
}  // namespace

TEST_CASE("stopPipeline() from a node thread: run() returns once the stop has completed") {
    std::shared_ptr<std::atomic<bool>> destroyed;
    {
        dai::Pipeline p(false);
        p.create<SelfStopNode>();
        destroyed = p.create<SlowStopNode>()->destroyed;
        p.run();
        REQUIRE_FALSE(p.isRunning());
    }
    REQUIRE(*destroyed);
}

TEST_CASE("stopPipeline() from a pipeline task: run() returns once the stop has completed") {
    std::shared_ptr<std::atomic<bool>> destroyed;
    {
        dai::Pipeline p(false);
        p.create<TaskStopNode>();
        destroyed = p.create<SlowStopNode>()->destroyed;
        p.run();
        REQUIRE_FALSE(p.isRunning());
    }
    REQUIRE(*destroyed);
}

TEST_CASE("stopPipeline() with a node whose onStop() throws: run() returns once the stop has completed") {
    std::shared_ptr<std::atomic<bool>> destroyed;
    {
        dai::Pipeline p(false);
        p.create<ThrowingStopNode>();
        p.create<SelfStopNode>();
        destroyed = p.create<SlowStopNode>()->destroyed;
        p.run();
        REQUIRE_FALSE(p.isRunning());
    }
    REQUIRE(*destroyed);
}

TEST_CASE("A node whose run() throws a non-runtime_error exception stops the pipeline") {
    dai::Pipeline p(false);
    p.create<LogicErrorNode>();
    p.run();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("Dropping the owning Pipeline stops and destroys it synchronously while a node holds getParentPipeline()") {
    std::shared_ptr<std::atomic<bool>> destroyed;
    std::optional<dai::Pipeline> p;
    p.emplace(false);
    auto node = p->create<BorrowedPipelineHolderNode>();
    auto holding = node->holding;
    auto stopSignaled = node->stopSignaled;
    auto allowExit = std::make_shared<Signal>();
    node->allowExit = allowExit;
    destroyed = node->destroyed;
    node.reset();
    p->start();
    REQUIRE(holding->waitFor(std::chrono::seconds(5)));

    auto resetDone = std::async(std::launch::async, [&p]() { p.reset(); });
    REQUIRE(stopSignaled->waitFor(std::chrono::seconds(5)));
    REQUIRE_FALSE(*destroyed);
    allowExit->set();
    resetDone.get();
    REQUIRE(*destroyed);
}

TEST_CASE("Copying, moving, and reassigning an owning Pipeline tears down only when the last owner drops") {
    std::shared_ptr<std::atomic<bool>> firstDestroyed;
    std::shared_ptr<std::atomic<bool>> secondDestroyed;
    {
        dai::Pipeline first(false);
        auto firstNode = first.create<BorrowedPipelineHolderNode>();
        auto firstHolding = firstNode->holding;
        firstDestroyed = firstNode->destroyed;
        firstNode.reset();
        first.start();
        REQUIRE(firstHolding->waitFor(std::chrono::seconds(5)));

        {
            dai::Pipeline copy = first;
            REQUIRE(copy.isRunning());
        }
        REQUIRE(first.isRunning());
        REQUIRE_FALSE(*firstDestroyed);

        dai::Pipeline second(false);
        auto secondNode = second.create<BorrowedPipelineHolderNode>();
        auto secondHolding = secondNode->holding;
        secondDestroyed = secondNode->destroyed;
        secondNode.reset();
        second.start();
        REQUIRE(secondHolding->waitFor(std::chrono::seconds(5)));

        first = second;
        REQUIRE(*firstDestroyed);
        REQUIRE(first.isRunning());
        REQUIRE(second.isRunning());
    }
    REQUIRE(*secondDestroyed);
}

TEST_CASE("A borrowed Pipeline from getParentPipeline() does not keep the pipeline running after the owner drops") {
    std::optional<dai::Pipeline> borrowed;
    std::shared_ptr<std::atomic<bool>> destroyed;
    {
        dai::Pipeline owner(false);
        auto node = owner.create<BorrowedPipelineHolderNode>();
        auto holding = node->holding;
        destroyed = node->destroyed;
        borrowed.emplace(node->getParentPipeline());
        node.reset();
        owner.start();
        REQUIRE(holding->waitFor(std::chrono::seconds(5)));
        REQUIRE(borrowed->isRunning());
    }
    REQUIRE_FALSE(borrowed->isRunning());
    REQUIRE_FALSE(*destroyed);
    borrowed.reset();
    REQUIRE(*destroyed);
}

TEST_CASE("Destroying an unrelated Pipeline from another pipeline's host node thread completes synchronously") {
    dai::Pipeline host(false);
    auto node = host.create<ForeignPipelineOwnerNode>();
    auto done = node->done;
    host.start();
    REQUIRE(done->waitFor(std::chrono::seconds(5)));
    REQUIRE(*node->foreignWasRunning);
    REQUIRE(*node->foreignDestroyed);
    host.wait();
    REQUIRE_FALSE(host.isRunning());
}

TEST_CASE("stop() from host nodes of two pipelines stopping each other returns") {
    dai::Pipeline a(false);
    dai::Pipeline b(false);
    auto barrier = std::make_shared<CrossStopBarrier>();
    auto nodeA = a.create<CrossPipelineStopNode>();
    auto nodeB = b.create<CrossPipelineStopNode>();
    nodeA->other = &b;
    nodeA->barrier = barrier;
    nodeB->other = &a;
    nodeB->barrier = barrier;
    a.start();
    b.start();
    a.wait();
    b.wait();
    REQUIRE_FALSE(a.isRunning());
    REQUIRE_FALSE(b.isRunning());
}

TEST_CASE("stop() from a host node thread holding a mutex returns when another node locks it") {
    dai::Pipeline p(false);
    auto stopper = p.create<MutexStopperNode>();
    auto waiter = p.create<MutexLoopNode>();
    waiter->state = stopper->state;
    p.start();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stopPipeline() from a worker thread joined by a host node returns") {
    dai::Pipeline p(false);
    p.create<WorkerStopNode>();
    p.start();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stop() returns when a host node loops on Pipeline::isRunning()") {
    dai::Pipeline p(false);
    p.create<PipelineLoopNode>();
    p.start();
    p.stop();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stop() from a queue callback returns when two host nodes send to that queue") {
    dai::Pipeline p(false);
    auto receiver = p.create<ReceiverNode>();
    p.create<SenderNode>()->out.link(receiver->in);
    p.create<SenderNode>()->out.link(receiver->in);
    std::atomic<bool> stopped{false};
    receiver->in.addCallback([&p, &stopped]() {
        if(stopped.exchange(true)) return;
        p.stop();
    });
    p.start();
    p.wait();
    REQUIRE(stopped);
}

TEST_CASE("stop() from a queue callback invoked by an external thread does not deadlock with a sending host node") {
    dai::Pipeline p(false);
    auto receiver = p.create<ReceiverNode>();
    auto sender = p.create<SenderNode>();
    auto startSending = std::make_shared<Signal>();
    auto sendingStarted = std::make_shared<Signal>();
    sender->startSending = startSending;
    sender->sendingStarted = sendingStarted;
    sender->out.link(receiver->in);
    std::atomic<bool> stopped{false};
    receiver->in.addCallback([&p, &stopped, startSending, sendingStarted]() {
        if(stopped.exchange(true)) return;
        startSending->set();
        sendingStarted->waitFor(std::chrono::seconds(5));
        p.stop();
    });
    p.start();
    receiver->in.trySend(std::make_shared<dai::Buffer>());
    p.wait();
    REQUIRE(stopped);
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stop() returns only after the host node threads have finished") {
    dai::Pipeline p(false);
    auto node = p.create<SlowFinishNode>();
    const auto stopSignaled = node->stopSignaled;
    const auto allowFinish = node->allowFinish;
    const auto finished = node->finished;
    node.reset();
    p.start();
    auto stopping = std::async(std::launch::async, [&p]() { p.stop(); });
    REQUIRE(stopSignaled->waitFor(std::chrono::seconds(5)));
    REQUIRE_FALSE(*finished);
    allowFinish->set();
    stopping.get();
    REQUIRE(*finished);
    p.wait();
}

TEST_CASE("Restarting a pipeline after stop() processes newly added tasks") {
    dai::Pipeline p(false);
    p.create<BorrowedPipelineHolderNode>();
    p.start();
    p.stop();
    p.wait();
    p.start();
    std::atomic<int> ran{0};
    p.addTask([&ran]() { ++ran; });
    p.processTasks(true, 1.0);
    REQUIRE(ran == 1);
    p.stop();
    p.wait();
}

TEST_CASE("Dropping the last owning Pipeline on its own host node thread returns and the pipeline stops") {
    std::shared_ptr<Signal> release;
    std::shared_ptr<Signal> handed;
    std::shared_ptr<Signal> dropped;
    std::shared_ptr<Signal> destroyed;
    {
        dai::Pipeline p(false);
        release = p.create<HoldUntilReleasedNode>()->release;
        auto node = p.create<LastOwnerNode>();
        handed = node->handed;
        dropped = node->dropped;
        destroyed = node->destroyed;
        node->owner->emplace(p);
        node.reset();
        p.start();
    }
    handed->set();
    REQUIRE(dropped->waitFor(std::chrono::seconds(2)));
    release->set();
    REQUIRE(destroyed->waitFor(std::chrono::seconds(5)));
}

TEST_CASE("stop() on the thread of start() during the build stops the pipeline after start()") {
    dai::Pipeline p(false);
    p.create<StopInBuildNode>();
    p.start();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stop() from onStart() stops the pipeline after start()") {
    dai::Pipeline p(false);
    p.create<StopInOnStartNode>();
    p.start();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("stop() from onStop() returns") {
    dai::Pipeline p(false);
    p.create<StopInOnStopNode>();
    p.start();
    p.stop();
    p.wait();
    REQUIRE_FALSE(p.isRunning());
}

TEST_CASE("Dropping the last owning Pipeline in onStop() returns and the pipeline stops") {
    std::shared_ptr<Signal> handed;
    std::shared_ptr<Signal> destroyed;
    {
        dai::Pipeline p(false);
        auto node = p.create<DropOwnerInOnStopNode>();
        handed = node->handed;
        destroyed = node->destroyed;
        node->owner->emplace(p);
        node.reset();
        p.start();
    }
    handed->set();
    REQUIRE(destroyed->waitFor(std::chrono::seconds(5)));
}
