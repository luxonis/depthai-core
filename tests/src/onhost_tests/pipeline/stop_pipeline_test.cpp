#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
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
    std::shared_ptr<std::atomic<bool>> destroyed = std::make_shared<std::atomic<bool>>(false);
    std::chrono::milliseconds exitDelay{0};

    ~BorrowedPipelineHolderNode() override {
        *destroyed = true;
    }

    void run() override {
        auto pipeline = getParentPipeline();
        holding->set();
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        if(exitDelay.count() > 0) {
            std::this_thread::sleep_for(exitDelay);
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
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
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
    {
        std::optional<dai::Pipeline> p;
        p.emplace(false);
        auto node = p->create<BorrowedPipelineHolderNode>();
        auto holding = node->holding;
        destroyed = node->destroyed;
        node->exitDelay = std::chrono::milliseconds(50);
        node.reset();
        p->start();
        REQUIRE(holding->waitFor(std::chrono::seconds(5)));
        p.reset();
        REQUIRE(*destroyed);
    }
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
