#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>

#include "depthai/depthai.hpp"

// Host-only checks for Node::stopPipeline() (no device required)

namespace {
// Keeps the thread that runs the pipeline busy with a task (like a display node), then calls stopPipeline() from its own thread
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

// Calls stopPipeline() from a pipeline task, which runs on the thread that runs the pipeline
// (like processGroup() of a host node with sendProcessingToPipeline(true))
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

// Created last, so it is stopped last. Its slow stop() (like a device close) keeps the pipeline stop
// running after all node threads have exited.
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

// Its onStop() throws, like a user node with a bug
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
// Finishes its work after the stop signal, like a DynamicCalibration solve that is still running
class SlowFinishNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SlowFinishNode> {
   public:
    constexpr static const char* NAME = "SlowFinishNode";
    std::shared_ptr<std::atomic<bool>> finished = std::make_shared<std::atomic<bool>>(false);
    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        *finished = true;
    }
};
// Loops on the pipeline state instead of mainLoop()
class PipelineLoopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, PipelineLoopNode> {
   public:
    constexpr static const char* NAME = "PipelineLoopNode";
    void run() override {
        while(getParentPipeline().isRunning()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class SenderNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, SenderNode> {
   public:
    constexpr static const char* NAME = "SenderNode";
    Output out{*this, {"out", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, false}}}}};
    void run() override {
        while(mainLoop()) {
            out.send(std::make_shared<dai::Buffer>());
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class ReceiverNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, ReceiverNode> {
   public:
    constexpr static const char* NAME = "ReceiverNode";
    Input in{*this, {"in", DEFAULT_GROUP, false, 4, {{{dai::DatatypeEnum::Buffer, false}}}}};
    void run() override {
        while(mainLoop()) {
            in.tryGet();
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

struct SharedMutexState {
    std::mutex mtx;
    std::atomic<bool> holding{false};
    std::atomic<bool> waiterReady{false};
};

class MutexStopperNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, MutexStopperNode> {
   public:
    constexpr static const char* NAME = "MutexStopperNode";
    std::shared_ptr<SharedMutexState> state = std::make_shared<SharedMutexState>();
    void run() override {
        {
            std::lock_guard<std::mutex> lock(state->mtx);
            state->holding = true;
            while(!state->waiterReady && mainLoop()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));  // The other node now blocks on state->mtx
            getParentPipeline().stop();
        }
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class MutexLoopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, MutexLoopNode> {
   public:
    constexpr static const char* NAME = "MutexLoopNode";
    std::shared_ptr<SharedMutexState> state;
    void run() override {
        while(!state->holding && mainLoop()) {  // Locking earlier could block the stopper node before it holds the mutex
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        state->waiterReady = true;
        while(mainLoop()) {
            std::lock_guard<std::mutex> lock(state->mtx);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

class WorkerStopNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, WorkerStopNode> {
   public:
    constexpr static const char* NAME = "WorkerStopNode";
    void run() override {
        std::thread worker([this]() {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            stopPipeline();
        });
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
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
    void run() override {
        {
            std::unique_lock<std::mutex> lock(barrier->mtx);
            ++barrier->arrived;
            barrier->cv.notify_all();
            barrier->cv.wait(lock, [this]() { return barrier->arrived == 2 || !isRunning(); });
        }
        other->stop();
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

}  // namespace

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
    a.wait();  // A hang fails through the ctest timeout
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
    p.wait();  // A hang fails through the ctest timeout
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
    p.stop();  // A hang fails through the ctest timeout
    p.wait();
}

TEST_CASE("stop() from a queue callback returns when two host nodes send to that queue") {
    dai::Pipeline p(false);
    auto receiver = p.create<ReceiverNode>();
    p.create<SenderNode>()->out.link(receiver->in);
    p.create<SenderNode>()->out.link(receiver->in);
    std::atomic<bool> stopped{false};
    receiver->in.addCallback([&p, &stopped]() {
        if(stopped.exchange(true)) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));  // The other sender now waits for this callback's mutex
        p.stop();
    });
    p.start();
    p.wait();  // A hang fails through the ctest timeout
    REQUIRE(stopped);
}

TEST_CASE("stop() returns only after the host node threads have finished") {
    dai::Pipeline p(false);
    const auto finished = p.create<SlowFinishNode>()->finished;
    p.start();
    p.stop();
    REQUIRE(*finished);
    p.wait();
}

TEST_CASE("stopPipeline() from a node thread: run() returns once the stop has completed") {
    std::shared_ptr<std::atomic<bool>> destroyed;
    {
        dai::Pipeline p(false);
        p.create<SelfStopNode>();
        destroyed = p.create<SlowStopNode>()->destroyed;
        p.run();
        REQUIRE_FALSE(p.isRunning());
    }
    // The stop holds no reference to the pipeline, it is destroyed with the last user reference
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
        // Created first, so it is stopped first: the stop must go on to the other nodes, and its own thread must still exit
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
