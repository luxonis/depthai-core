#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <thread>

#include "depthai/depthai.hpp"

// Host-only checks for the queue of pipeline tasks (processGroup() of host nodes with sendProcessingToPipeline(true))

namespace {
using namespace std::chrono_literals;

constexpr int MESSAGE_COUNT = 200;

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
    Producer producer(p, *node);

    REQUIRE(waitUntilSettled(producer.sent, MESSAGE_COUNT) == MESSAGE_COUNT);
    REQUIRE(node->processed == 0);
    drain(p, *node, MESSAGE_COUNT);
    REQUIRE(node->processed == MESSAGE_COUNT);

    p.stop();
}
