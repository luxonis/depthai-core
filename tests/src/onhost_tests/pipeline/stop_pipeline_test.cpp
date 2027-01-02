#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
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
