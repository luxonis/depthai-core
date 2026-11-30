#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"

// Host-only checks for the queue of pipeline tasks (processGroup() of host nodes with sendProcessingToPipeline(true))

namespace {
using namespace std::chrono_literals;

constexpr int MESSAGE_COUNT = 200;
constexpr int DROP_COUNT = 600;  // With 4 nodes, develop aborts in nearly every run
constexpr int NODE_COUNT = 4;

class CountingNode : public dai::NodeCRTP<dai::node::HostNode, CountingNode> {
   public:
    constexpr static const char* NAME = "CountingNode";
    Input& in = inputs["in"];
    std::atomic<int> processed{0};

    std::shared_ptr<dai::Buffer> processGroup(std::shared_ptr<dai::MessageGroup>) override {
        ++processed;
        return nullptr;
    }
};

// Sends MESSAGE_COUNT messages to the node; every queue before the pipeline task queue blocks and holds one message,
// so the producer can only run ahead of the task queue by a small fixed number of messages
struct Producer {
    dai::Pipeline& pipeline;
    std::atomic<int> sent{0};
    std::thread thread;

    Producer(dai::Pipeline& pipeline, CountingNode& node) : pipeline(pipeline) {
        node.in.setBlocking(true);
        node.in.setMaxSize(1);
        auto queue = node.in.createInputQueue(1, true);
        node.sendProcessingToPipeline(true);
        pipeline.start();
        thread = std::thread([this, queue]() {
            try {
                for(int i = 0; i < MESSAGE_COUNT; ++i) {
                    auto msg = std::make_shared<dai::Buffer>();
                    msg->setSequenceNum(i);
                    queue->send(msg);
                    ++sent;
                }
            } catch(const dai::MessageQueue::QueueException&) {  // The pipeline stopped while the send waited
            }
        });
    }
    ~Producer() {
        pipeline.stop();  // Unblocks a waiting send also when a check failed
        if(thread.joinable()) thread.join();
    }
};

// Returns once the counter reached target, or did not change for a while (its thread is blocked)
int waitUntilSettled(const std::atomic<int>& counter, int target) {
    int last = -1;
    auto lastChange = std::chrono::steady_clock::now();
    const auto deadline = lastChange + 20s;
    while(std::chrono::steady_clock::now() < deadline) {
        const int now = counter;
        if(now >= target) {
            return now;
        }
        if(now != last) {
            last = now;
            lastChange = std::chrono::steady_clock::now();
        } else if(std::chrono::steady_clock::now() - lastChange > 1s) {
            break;
        }
        std::this_thread::sleep_for(10ms);
    }
    return last;
}

void drain(dai::Pipeline& pipeline, CountingNode& node, int expected) {
    const auto deadline = std::chrono::steady_clock::now() + 10s;
    while(node.processed < expected && std::chrono::steady_clock::now() < deadline) {
        pipeline.processTasks(true, 0.1);
    }
}
}  // namespace

TEST_CASE("Pipeline task queue: no limit by default, a producer is never held back by unprocessed tasks") {
    dai::Pipeline p(false);
    auto node = p.create<CountingNode>();
    REQUIRE(p.getTaskQueueMaxSize() == std::numeric_limits<unsigned int>::max());
    REQUIRE(p.getTaskQueueBlocking());
    Producer producer(p, *node);

    REQUIRE(waitUntilSettled(producer.sent, MESSAGE_COUNT) == MESSAGE_COUNT);
    REQUIRE(node->processed == 0);
    drain(p, *node, MESSAGE_COUNT);
    REQUIRE(node->processed == MESSAGE_COUNT);

    p.stop();
}

TEST_CASE("Pipeline task queue: a size of 0 is rejected") {
    dai::Pipeline p(false);
    REQUIRE_THROWS_AS(p.setTaskQueueMaxSize(0), std::invalid_argument);
}

TEST_CASE("Pipeline task queue: a blocking limit holds back a host node, and stop() releases it") {
    // Each queue before the task queue holds a fixed number of messages, so the difference of two limits is exact
    auto sentWithLimit = [](unsigned int maxSize) {
        dai::Pipeline p(false);
        auto node = p.create<CountingNode>();
        p.setTaskQueueMaxSize(maxSize);
        REQUIRE(p.getTaskQueueMaxSize() == maxSize);
        Producer producer(p, *node);
        const int sent = waitUntilSettled(producer.sent, MESSAGE_COUNT);
        REQUIRE(sent < MESSAGE_COUNT);
        REQUIRE(node->processed == 0);

        const auto stopStart = std::chrono::steady_clock::now();
        p.stop();
        REQUIRE(std::chrono::steady_clock::now() - stopStart < 1s);
        return sent;
    };
    REQUIRE(sentWithLimit(20) - sentWithLimit(4) == 16);
}

TEST_CASE("Pipeline task queue: dropping the pipeline without stop() while a host node waits for space destroys it") {
    std::optional<dai::Pipeline> p(std::in_place, false);
    auto node = p->create<CountingNode>();
    std::weak_ptr<CountingNode> weakNode = node;
    node->in.setBlocking(true);
    node->in.setMaxSize(1);
    auto queue = node->in.createInputQueue(1, true);
    node->sendProcessingToPipeline(true);
    p->setTaskQueueMaxSize(1);
    p->start();
    node.reset();

    std::atomic<int> sent{0};
    std::atomic<bool> senderDone{false};
    std::thread sender([queue, &sent, &senderDone]() {
        try {
            for(int i = 0; i < MESSAGE_COUNT; ++i) {
                queue->send(std::make_shared<dai::Buffer>());
                ++sent;
            }
        } catch(const dai::MessageQueue::QueueException&) {  // The pipeline stopped while the send waited
        }
        senderDone = true;
    });
    REQUIRE(waitUntilSettled(sent, MESSAGE_COUNT) < MESSAGE_COUNT);

    const auto dropStart = std::chrono::steady_clock::now();
    p.reset();
    const bool destroyed = weakNode.expired();
    while(!senderDone && std::chrono::steady_clock::now() - dropStart < 2s) {
        std::this_thread::sleep_for(10ms);
    }
    if(senderDone) {
        sender.join();
    } else {
        sender.detach();  // Still blocked: a join would hang the test binary
    }
    REQUIRE(destroyed);
    REQUIRE(senderDone);
    REQUIRE(std::chrono::steady_clock::now() - dropStart < 1s);
}

TEST_CASE("Pipeline task queue: a blocking limit stops addTask() at the limit, stop() releases it") {
    dai::Pipeline p(false);
    p.setTaskQueueMaxSize(3);
    p.start();
    std::atomic<int> pushed{0};
    struct Sender {
        dai::Pipeline& pipeline;
        std::thread thread;
        ~Sender() {
            pipeline.stop();  // Unblocks a waiting addTask() also when a check failed
            if(thread.joinable()) thread.join();
        }
    } sender{p, std::thread([&]() {
                 for(int i = 0; i < 10; ++i) {
                     p.addTask([]() {});
                     ++pushed;
                 }
             })};
    REQUIRE(waitUntilSettled(pushed, 10) == 3);

    const auto stopStart = std::chrono::steady_clock::now();
    p.stop();
    sender.thread.join();
    REQUIRE(std::chrono::steady_clock::now() - stopStart < 1s);
}

TEST_CASE("Pipeline task queue: a non-blocking limit drops the oldest tasks") {
    dai::Pipeline p(false);
    p.setTaskQueueMaxSize(3);
    p.setTaskQueueBlocking(false);
    REQUIRE_FALSE(p.getTaskQueueBlocking());
    std::vector<int> ran;
    for(int i = 0; i < 10; ++i) {
        p.addTask([&ran, i]() { ran.push_back(i); });
    }
    p.processTasks();
    REQUIRE(ran == std::vector<int>{7, 8, 9});
}

TEST_CASE("Pipeline task queue: dropping the last pipeline reference while a host node adds tasks does not abort") {
    // The drop must never run ~PipelineImpl on a node thread: it joins that thread, and a self-join aborts the process
    std::mt19937 rng(1);
    std::uniform_int_distribution<int> dropDelayUs(200, 1200);
    for(int i = 0; i < DROP_COUNT; ++i) {
        std::optional<dai::Pipeline> p(std::in_place, false);
        std::vector<std::shared_ptr<dai::InputQueue>> queues;
        for(int n = 0; n < NODE_COUNT; ++n) {
            auto node = p->create<CountingNode>();
            node->in.setBlocking(false);
            node->in.setMaxSize(4);
            queues.push_back(node->in.createInputQueue(4, false));
            node->sendProcessingToPipeline(true);
        }
        p->start();

        std::atomic<bool> stopSending{false};
        std::vector<std::thread> senders;
        for(const auto& queue : queues) {
            senders.emplace_back([queue, &stopSending]() {
                try {
                    while(!stopSending) {
                        queue->send(std::make_shared<dai::Buffer>());
                    }
                } catch(const dai::MessageQueue::QueueException&) {  // The pipeline stopped
                }
            });
        }
        std::this_thread::sleep_for(std::chrono::microseconds(dropDelayUs(rng)));
        p.reset();
        stopSending = true;
        for(auto& sender : senders) {
            sender.join();
        }
    }
    SUCCEED("no abort in " << DROP_COUNT << " drops");
}
