#include "../../helpers/fork_child.hpp"

#include <unistd.h>

#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <filesystem>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "depthai/log/LogCallback.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/Logging.hpp"
#include "utility/Resources.hpp"

// The library starts threads that a fork() child does not get: Resources unpacks the firmware on them, and the
// ThreadedNode logger writes from one.

using dai::test::exitedCleanly;
using dai::test::runInForkedChild;

TEST_CASE("a fork child gets the firmware while the parent is still unpacking it") {
    // The unpack takes hundreds of milliseconds, so this forks while it runs.
    dai::Resources::getInstance();
    const int status = runInForkedChild([] {
        (void)dai::Resources::getInstance().getDeviceFirmware(false);
        (void)dai::Resources::getInstance().getBootloaderFirmware();
    });
    REQUIRE(exitedCleanly(status));
}

TEST_CASE("a fork child exits through exit() without waiting for the parent's threads") {
    (void)dai::Resources::getInstance().getDeviceFirmware(false);
    const int status = runInForkedChild([] {});
    REQUIRE(exitedCleanly(status));
}

namespace {

class IdleNode : public dai::node::CustomThreadedNode<IdleNode> {
   public:
    void run() override {}
};

// Writes nothing. With `holding` set it keeps the console lock (console sinks format under it) until the test clears the flag.
class QuietFormatter : public spdlog::formatter {
   public:
    explicit QuietFormatter(std::shared_ptr<std::atomic<bool>> holding = nullptr) : holding(std::move(holding)) {}
    void format(const spdlog::details::log_msg&, spdlog::memory_buf_t&) override {
        if(holding == nullptr) return;
        *holding = true;
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while(*holding && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    }
    std::unique_ptr<spdlog::formatter> clone() const override {
        return std::make_unique<QuietFormatter>(holding);
    }

   private:
    std::shared_ptr<std::atomic<bool>> holding;  // shared: a queued message may be formatted after the test ends
};

}  // namespace

#if defined(__linux__)
TEST_CASE("a fork child starts no logging thread until it makes a node") {
    IdleNode parentNode;  // the parent's log pool runs
    const int status = runInForkedChild([] {
        const auto threads = std::distance(std::filesystem::directory_iterator("/proc/self/task"), std::filesystem::directory_iterator{});
        if(threads != 1) throw std::runtime_error("the child has " + std::to_string(threads) + " threads after fork()");
    });
    REQUIRE(exitedCleanly(status));
}
#endif

TEST_CASE("a node made before fork() and started in the child does not block on the parent's log queue") {
    IdleNode node;
    node.setLogLevel(dai::LogLevel::WARN);
    node.pimpl->logger->set_formatter(std::make_unique<QuietFormatter>());
    const int status = runInForkedChild([&node] {
        node.start();
        node.wait();
        // More than the 8192-message queue of the parent's pool, which nothing drains in the child.
        for(int i = 0; i < 10000; ++i) node.pimpl->logger->warn("child log {}", i);
    });
    REQUIRE(exitedCleanly(status));
}

TEST_CASE("fork() does not wait for a parent's stdout write and the child still logs") {
    auto holding = std::make_shared<std::atomic<bool>>(false);
    IdleNode parentNode;
    parentNode.setLogLevel(dai::LogLevel::WARN);
    parentNode.pimpl->logger->set_formatter(std::make_unique<QuietFormatter>(holding));
    parentNode.pimpl->logger->warn("parent log");  // like a write blocked on a full pipe
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(!*holding && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    REQUIRE(*holding);
    const auto forkStart = std::chrono::steady_clock::now();
    const int status = runInForkedChild([] {
        IdleNode node;
        node.setLogLevel(dai::LogLevel::WARN);
        node.pimpl->logger->set_formatter(std::make_unique<QuietFormatter>());
        node.pimpl->logger->warn("child log");
    });
    const auto forkTime = std::chrono::steady_clock::now() - forkStart;
    *holding = false;
    REQUIRE(exitedCleanly(status));
    REQUIRE(forkTime < std::chrono::seconds(2));  // the formatter holds the lock for 5 s
}

TEST_CASE("a fork child can log and remove a log callback that a parent thread was calling") {
    std::atomic<bool> entered{false};
    std::atomic<bool> release{false};
    const int id = dai::addLogCallback([&](dai::LogMessage msg) {
        if(msg.payload != "fork_child_test blocked") return;
        entered = true;
        while(!release) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    });
    std::thread logger([] { dai::Logging::getInstance().logger.error("fork_child_test blocked"); });
    while(!entered) std::this_thread::sleep_for(std::chrono::milliseconds(1));

    const int status = runInForkedChild(
        [id] {
            dai::Logging::getInstance().logger.error("fork_child_test in the child");
            if(!dai::removeLogCallback(id)) throw std::runtime_error("the child lost the callback");
        },
        dai::test::ChildExit::Immediate);
    release = true;
    logger.join();
    REQUIRE(dai::removeLogCallback(id));
    REQUIRE(exitedCleanly(status));
}
