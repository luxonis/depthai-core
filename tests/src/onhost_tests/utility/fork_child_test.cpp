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

#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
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

// Writes nothing. With `entered` set it pauses first: console sinks format under the console lock every sink shares.
class QuietFormatter : public spdlog::formatter {
   public:
    explicit QuietFormatter(std::atomic<bool>* entered = nullptr) : entered(entered) {}
    void format(const spdlog::details::log_msg&, spdlog::memory_buf_t&) override {
        if(entered == nullptr) return;
        *entered = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
    }
    std::unique_ptr<spdlog::formatter> clone() const override {
        return std::make_unique<QuietFormatter>(entered);
    }

   private:
    std::atomic<bool>* entered;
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

TEST_CASE("a fork child logs and exits while a parent thread holds the console lock") {
    std::atomic<bool> formatting{false};
    IdleNode parentNode;
    parentNode.setLogLevel(dai::LogLevel::WARN);
    parentNode.pimpl->logger->set_formatter(std::make_unique<QuietFormatter>(&formatting));
    parentNode.pimpl->logger->warn("parent log");  // the parent's log thread now holds the console lock for a while
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(!formatting && std::chrono::steady_clock::now() < deadline) std::this_thread::yield();
    REQUIRE(formatting);
    const int status = runInForkedChild([] {
        IdleNode node;
        node.setLogLevel(dai::LogLevel::WARN);
        node.pimpl->logger->set_formatter(std::make_unique<QuietFormatter>());
        node.pimpl->logger->warn("child log");
    });
    REQUIRE(exitedCleanly(status));
}
