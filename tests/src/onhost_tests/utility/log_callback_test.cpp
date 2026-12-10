#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/log/LogCallback.hpp"
#include "utility/Logging.hpp"

namespace {

class Collector {
   public:
    void add(const dai::LogMessage& msg) {
        std::unique_lock<std::mutex> l(mtx);
        messages.push_back(msg);
        cv.notify_all();
    }

    std::vector<dai::LogMessage> withPayload(const std::string& text) {
        std::unique_lock<std::mutex> l(mtx);
        std::vector<dai::LogMessage> found;
        for(const auto& msg : messages) {
            if(msg.payload.find(text) != std::string::npos) found.push_back(msg);
        }
        return found;
    }

    bool waitFor(const std::string& text, size_t count = 1) {
        auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while(std::chrono::steady_clock::now() < deadline) {
            if(withPayload(text).size() >= count) return true;
            std::unique_lock<std::mutex> l(mtx);
            cv.wait_for(l, std::chrono::milliseconds(10));
        }
        return false;
    }

   private:
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<dai::LogMessage> messages;
};

class ThrowingNode : public dai::NodeCRTP<dai::node::ThreadedHostNode, ThrowingNode> {
   public:
    constexpr static const char* NAME = "ThrowingNode";
    void run() override {
        throw std::runtime_error("log_callback_test node error");
    }
};

auto& libraryLogger() {
    return dai::Logging::getInstance().logger;
}

// The tests log at warn and above, whatever DEPTHAI_LEVEL is
class ScopedLibraryLevel {
   public:
    explicit ScopedLibraryLevel(spdlog::level::level_enum level) : previous(libraryLogger().level()) {
        libraryLogger().set_level(level);
    }
    ~ScopedLibraryLevel() {
        libraryLogger().set_level(previous);
    }

   private:
    spdlog::level::level_enum previous;
};

class ScopedLogCallback {
   public:
    explicit ScopedLogCallback(std::function<void(dai::LogMessage)> callback) : id(dai::addLogCallback(std::move(callback))) {}
    ~ScopedLogCallback() {
        dai::removeLogCallback(id);
    }
    const int id;
};

}  // namespace

TEST_CASE("Library log messages reach the callback until it is removed") {
    ScopedLibraryLevel level(spdlog::level::warn);
    Collector collector;
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    libraryLogger().warn("log_callback_test warn {}", 1);
    libraryLogger().error("log_callback_test error");

    auto warns = collector.withPayload("log_callback_test warn 1");
    REQUIRE(warns.size() == 1);
    REQUIRE(warns[0].level == dai::LogLevel::WARN);
    REQUIRE(warns[0].nodeIdName == "depthai");
    REQUIRE(warns[0].payload == "log_callback_test warn 1");
    REQUIRE(warns[0].time.sec > 0);
    REQUIRE(warns[0].colorRangeStart == 0);
    REQUIRE(warns[0].colorRangeEnd == 0);
    auto errors = collector.withPayload("log_callback_test error");
    REQUIRE(errors.size() == 1);
    REQUIRE(errors[0].level == dai::LogLevel::ERR);

    REQUIRE(dai::removeLogCallback(callback.id));
    REQUIRE_FALSE(dai::removeLogCallback(callback.id));
    libraryLogger().warn("log_callback_test after remove");
    REQUIRE(collector.withPayload("log_callback_test after remove").empty());
}

TEST_CASE("Messages below the library log level do not reach the callback") {
    ScopedLibraryLevel level(spdlog::level::warn);
    Collector collector;
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    libraryLogger().info("log_callback_test info");
    libraryLogger().warn("log_callback_test level warn");

    REQUIRE(collector.withPayload("log_callback_test info").empty());
    REQUIRE(collector.withPayload("log_callback_test level warn").size() == 1);
}

TEST_CASE("A deprecation warning of a datatype reaches the callback") {
    ScopedLibraryLevel level(spdlog::level::warn);
    Collector collector;
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    dai::PointCloudConfig config;
    config.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_A, true);

    auto warns = collector.withPayload("setTargetCoordinateSystem(CameraBoardSocket, bool) is deprecated");
    REQUIRE(warns.size() == 1);
    REQUIRE(warns[0].level == dai::LogLevel::WARN);
    REQUIRE(warns[0].nodeIdName == "depthai");
}

TEST_CASE("Host node log messages reach the callback from the logger thread") {
    Collector collector;
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    {
        dai::Pipeline pipeline(false);
        pipeline.create<ThrowingNode>();
        // run() returns after the node thread has ended: a stop() here could drop the pipeline while that thread stops it
        pipeline.run();
        REQUIRE(collector.waitFor("log_callback_test node error"));
    }

    auto errors = collector.withPayload("log_callback_test node error");
    REQUIRE(errors.size() == 1);
    REQUIRE(errors[0].level == dai::LogLevel::ERR);
    REQUIRE(errors[0].nodeIdName == "ThreadedNode");
}

TEST_CASE("Two threads log at the same time") {
    ScopedLibraryLevel level(spdlog::level::warn);
    Collector collector;
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    constexpr int perThread = 500;
    auto logMany = [](const char* name) {
        for(int i = 0; i < perThread; i++) {
            libraryLogger().warn("log_callback_test {} {}", name, i);
        }
    };
    std::thread a(logMany, "threadA");
    std::thread b(logMany, "threadB");
    a.join();
    b.join();

    REQUIRE(collector.withPayload("log_callback_test threadA").size() == perThread);
    REQUIRE(collector.withPayload("log_callback_test threadB").size() == perThread);
}

TEST_CASE("A callback can log and remove itself") {
    ScopedLibraryLevel level(spdlog::level::warn);
    std::atomic<int> calls{0};
    std::atomic<int> id{-1};
    std::atomic<bool> removed{false};
    id = dai::addLogCallback([&](dai::LogMessage) {
        calls++;
        libraryLogger().warn("log_callback_test from inside the callback");
        removed = dai::removeLogCallback(id);
    });

    libraryLogger().warn("log_callback_test self remove");
    libraryLogger().warn("log_callback_test self remove again");

    REQUIRE(calls == 1);
    REQUIRE(removed);
}

TEST_CASE("A callback that throws does not stop the other callbacks") {
    ScopedLibraryLevel level(spdlog::level::warn);
    Collector collector;
    ScopedLogCallback throwing([](dai::LogMessage) { throw std::runtime_error("callback error"); });
    ScopedLogCallback callback([&](dai::LogMessage msg) { collector.add(msg); });

    libraryLogger().warn("log_callback_test throw 1");
    libraryLogger().warn("log_callback_test throw 2");

    REQUIRE(collector.withPayload("log_callback_test throw").size() == 2);
}

TEST_CASE("removeLogCallback waits for a call on another thread") {
    ScopedLibraryLevel level(spdlog::level::warn);
    std::atomic<bool> entered{false};
    std::atomic<bool> finished{false};
    int id = dai::addLogCallback([&](dai::LogMessage msg) {
        if(msg.payload != "log_callback_test slow") return;
        entered = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        finished = true;
    });
    std::thread logger([]() { libraryLogger().warn("log_callback_test slow"); });
    while(!entered) std::this_thread::sleep_for(std::chrono::milliseconds(1));

    REQUIRE(dai::removeLogCallback(id));
    REQUIRE(finished);
    logger.join();
}

TEST_CASE("A callback is never called after its removal returns while other threads log") {
    ScopedLibraryLevel level(spdlog::level::warn);
    std::atomic<bool> stop{false};
    std::atomic<bool> calledAfterRemove{false};
    std::atomic<int> calls{0};
    std::vector<std::thread> loggers;
    for(int i = 0; i < 4; i++) {
        loggers.emplace_back([&]() {
            while(!stop) libraryLogger().warn("log_callback_test churn");
        });
    }
    for(int round = 0; round < 500; round++) {
        auto removed = std::make_shared<std::atomic<bool>>(false);
        int id = dai::addLogCallback([&, removed](dai::LogMessage) {
            calls++;
            if(*removed) calledAfterRemove = true;
        });
        std::this_thread::sleep_for(std::chrono::microseconds(100));
        REQUIRE(dai::removeLogCallback(id));
        *removed = true;
    }
    stop = true;
    for(auto& t : loggers) t.join();
    REQUIRE_FALSE(calledAfterRemove);
    REQUIRE(calls > 0);
}
