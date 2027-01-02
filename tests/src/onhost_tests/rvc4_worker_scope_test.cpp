#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utilities/FpsRegulator.hpp"
#include "utilities/WorkerScope.hpp"

using dai::gate::FpsRegulator;
using dai::gate::WorkerScope;

namespace {

class Signal {
   public:
    void set() {
        {
            std::lock_guard<std::mutex> lock(mtx);
            signaled = true;
        }
        cv.notify_all();
    }

    void wait() {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this]() { return signaled; });
    }

   private:
    std::mutex mtx;
    std::condition_variable cv;
    bool signaled = false;
};

class Sink : public dai::NodeCRTP<dai::node::ThreadedHostNode, Sink> {
   public:
    constexpr static const char* NAME = "Sink";
    Output out{*this, {"out", DEFAULT_GROUP, {{{dai::DatatypeEnum::ImgFrame, true}}}}};
    void run() override {}
};

}  // namespace

TEST_CASE("WorkerScope cancels sibling workers and invokes onError when one worker throws", "[WorkerScope]") {
    dai::MessageQueue siblingQueue(4, true);
    Signal siblingStarted;
    std::atomic<int> cancelCount{0};
    std::atomic<int> errorCount{0};
    std::atomic<int> queueClosedCount{0};
    std::string errorMessage;
    std::mutex msgMtx;

    WorkerScope workers(
        [&]() {
            cancelCount.fetch_add(1, std::memory_order_relaxed);
            siblingQueue.close();
        },
        [&](const std::exception& e) {
            errorCount.fetch_add(1, std::memory_order_relaxed);
            std::lock_guard<std::mutex> lock(msgMtx);
            errorMessage = e.what();
        },
        [&](const dai::MessageQueue::QueueException&) { queueClosedCount.fetch_add(1, std::memory_order_relaxed); });

    workers.spawn([&]() {
        siblingStarted.set();
        siblingQueue.get();
    });
    workers.spawn([&]() {
        siblingStarted.wait();
        throw std::runtime_error("worker failure");
    });

    workers.join();

    CHECK(workers.isCancelled());
    CHECK(cancelCount.load() == 1);
    CHECK(errorCount.load() == 1);
    CHECK(queueClosedCount.load() == 1);
    CHECK(errorMessage == "worker failure");
}

TEST_CASE("WorkerScope routes QueueException to onQueueClosed without calling onError", "[WorkerScope]") {
    dai::MessageQueue queue(4, true);
    std::atomic<int> errorCount{0};
    std::atomic<int> queueClosedCount{0};
    std::atomic<int> cancelCount{0};

    WorkerScope workers(
        [&]() {
            cancelCount.fetch_add(1, std::memory_order_relaxed);
            queue.close();
        },
        [&](const std::exception&) { errorCount.fetch_add(1, std::memory_order_relaxed); },
        [&](const dai::MessageQueue::QueueException&) { queueClosedCount.fetch_add(1, std::memory_order_relaxed); });

    workers.spawn([&]() { queue.get(); });
    queue.close();
    workers.join();

    CHECK(workers.isCancelled());
    CHECK(errorCount.load() == 0);
    CHECK(queueClosedCount.load() == 1);
    CHECK(cancelCount.load() == 1);
}

TEST_CASE("WorkerScope destructor cancels and joins running workers on exception unwind", "[WorkerScope]") {
    dai::MessageQueue queue(4, true);
    Signal started;
    std::atomic<bool> workerExited{false};
    bool caught = false;

    try {
        WorkerScope workers([&]() { queue.close(); });
        workers.spawn([&]() {
            started.set();
            try {
                queue.get();
            } catch(const dai::MessageQueue::QueueException&) {
                workerExited.store(true, std::memory_order_release);
                throw;
            }
        });
        started.wait();
        throw std::runtime_error("owner error");
    } catch(const std::runtime_error&) {
        caught = true;
    }

    CHECK(caught);
    CHECK(workerExited.load(std::memory_order_acquire));
}

TEST_CASE("WorkerScope skips spawning after cancel", "[WorkerScope]") {
    std::atomic<int> ran{0};
    WorkerScope workers;
    workers.cancel();
    workers.spawn([&]() { ran.fetch_add(1, std::memory_order_relaxed); });
    workers.join();
    CHECK(ran.load() == 0);
    CHECK(workers.size() == 0);
}

TEST_CASE("FpsRegulator invokes onFailure on worker exception and joins on destruction", "[WorkerScope][FpsRegulator]") {
    dai::MessageQueue outQueue(4, false);
    Signal failed;
    std::atomic<int> failureCount{0};

    {
        FpsRegulator regulator(30.0f, 30.0f, &outQueue, nullptr, [&]() {
            failureCount.fetch_add(1, std::memory_order_relaxed);
            failed.set();
        });
        regulator.run(true);

        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::milliseconds(33)));
        regulator.inQueue.send(frame);

        auto received = outQueue.get<dai::ImgFrame>();
        REQUIRE(received != nullptr);
    }
    CHECK(failureCount.load() == 0);

    {
        dai::Pipeline pipeline(false);
        auto sink = pipeline.create<Sink>();
        FpsRegulator regulator(
            30.0f,
            30.0f,
            &sink->out,
            [](const std::shared_ptr<dai::ImgFrame>&) -> std::shared_ptr<dai::ImgFrame> { throw std::runtime_error("convert boom"); },
            nullptr,
            [&]() {
                failureCount.fetch_add(1, std::memory_order_relaxed);
                failed.set();
            });
        regulator.run(true);

        auto frame = std::make_shared<dai::ImgFrame>();
        frame->setTimestampDevice(std::chrono::steady_clock::time_point(std::chrono::milliseconds(33)));
        regulator.inQueue.send(frame);
        failed.wait();
    }
    CHECK(failureCount.load() == 1);
}
