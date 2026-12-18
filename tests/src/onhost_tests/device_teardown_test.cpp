// Tests the teardown helpers of src/device/DeviceCloseHelpers.hpp. DeviceBase needs a device (XLink) to construct, so FakeDevice
// wires the helpers up the way DeviceBase::close(), closeImpl() and ~DeviceBase() do; it does not run DeviceBase itself.
#include <atomic>
#include <catch2/catch_all.hpp>
#include <condition_variable>
#include <functional>
#include <future>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include "device/DeviceCloseHelpers.hpp"

namespace {

/// Blocks waitForAll() until arrive() was called expectedCount times
class StartBarrier {
   public:
    explicit StartBarrier(int expectedCount) : expected(expectedCount) {}
    void arrive() {
        {
            std::lock_guard<std::mutex> lock(mtx);
            ++arrived;
        }
        cv.notify_all();
    }
    void waitForAll() {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this]() { return arrived >= expected; });
    }

   private:
    const int expected;
    int arrived{0};
    std::mutex mtx;
    std::condition_variable cv;
};

class FakeDevice {
   public:
    FakeDevice(std::function<void()> failureFn, std::string& logOut) : failure(std::move(failureFn)), destructorLog(logOut) {
        auto waitForLinkClose = [this]() {  // Like a stream read that only a closed connection unblocks
            std::unique_lock<std::mutex> lock(linkMtx);
            linkCv.wait(lock, [this]() { return linkClosed; });
        };
        watchdogThread = std::thread(waitForLinkClose);
        telemetryThread = std::thread(waitForLinkClose);
    }
    FakeDevice(const FakeDevice&) = delete;
    FakeDevice& operator=(const FakeDevice&) = delete;
    FakeDevice(FakeDevice&&) = delete;
    FakeDevice& operator=(FakeDevice&&) = delete;
    ~FakeDevice() {
        dai::detail::closeNoexcept([this]() { close(); }, [this](const char* what) { destructorLog = what; });
        for(std::thread* t : {&watchdogThread, &telemetryThread, &callbackThread}) {  // As the fallback join pass of ~DeviceBase()
            try {
                if(t->joinable() && t->get_id() != std::this_thread::get_id()) t->join();
            } catch(...) {  // NOLINT(bugprone-empty-catch): nothing may leave a destructor
            }
        }
    }

    void close() {
        dai::detail::closeOnce(
            closedMtx,
            closed,
            [this]() { closeImpl(); },
            [this]() {
                closeLink();
                if(telemetryThread.joinable()) telemetryThread.join();
                teardownDone = true;
            });
    }
    bool isClosed() const {
        std::lock_guard<std::mutex> lock(closedMtx);
        return closed;
    }

    std::function<void()> closeImplHook;  // Set before close() can run
    std::atomic<int> closeImplCalls{0};
    std::atomic<bool> teardownDone{false};
    std::thread watchdogThread;
    std::thread telemetryThread;
    std::thread callbackThread;  // Like the logging and monitor threads, which run user callbacks

   private:
    void closeImpl() {
        ++closeImplCalls;
        if(closeImplHook) closeImplHook();
        dai::detail::TeardownErrors errors;
        if(failure) errors.run(failure);  // Before the link close and the joins, as the RPC calls in DeviceBase::closeImpl()
        closeLink();
        errors.join(watchdogThread);
        errors.join(callbackThread);
        errors.rethrow();
    }
    void closeLink() {
        {
            std::lock_guard<std::mutex> lock(linkMtx);
            linkClosed = true;
        }
        linkCv.notify_all();
    }

    std::function<void()> failure;
    std::string& destructorLog;
    mutable std::mutex closedMtx;
    bool closed{false};
    std::mutex linkMtx;
    std::condition_variable linkCv;
    bool linkClosed{false};
};

const auto ioError = []() { throw std::system_error(std::make_error_code(std::errc::io_error), "Device already closed or disconnected"); };
const auto throwingLog = [](const char*) { throw std::runtime_error("log failed"); };

struct ConcurrentCloseResult {
    int rethrown{0};
    int otherErrors{0};
    int returnedEarly{0};
};

/// Starts callerCount close() calls; closeImpl() runs only once all callers are running, so they overlap with it
ConcurrentCloseResult closeConcurrently(FakeDevice& device, int callerCount) {
    StartBarrier barrier(callerCount);
    device.closeImplHook = [&barrier]() { barrier.waitForAll(); };
    std::atomic<int> rethrown{0};
    std::atomic<int> otherErrors{0};
    std::atomic<int> returnedEarly{0};
    std::vector<std::thread> callers;
    for(int i = 0; i < callerCount; ++i) {
        callers.emplace_back([&]() {
            barrier.arrive();
            try {
                device.close();
            } catch(const std::system_error&) {
                ++rethrown;
            } catch(...) {
                ++otherErrors;
            }
            if(!device.teardownDone) ++returnedEarly;
        });
    }
    for(auto& caller : callers) caller.join();
    return {rethrown.load(), otherErrors.load(), returnedEarly.load()};
}

}  // namespace

TEST_CASE("T1: the destructor does not terminate when closeImpl() throws std::system_error") {
    std::string log;
    { FakeDevice device(ioError, log); }  // An escaping exception or a joinable std::thread member would call std::terminate()
    REQUIRE(log.find("Device already closed or disconnected") != std::string::npos);
}

TEST_CASE("T2: close() joins all threads and marks the device closed before it rethrows") {
    std::string log;
    FakeDevice device(ioError, log);
    REQUIRE_THROWS_AS(device.close(), std::system_error);
    REQUIRE_FALSE(device.watchdogThread.joinable());
    REQUIRE_FALSE(device.telemetryThread.joinable());
    REQUIRE(device.isClosed());
    REQUIRE_NOTHROW(device.close());  // Closed: later calls are no-ops
    REQUIRE(device.closeImplCalls == 1);
}

TEST_CASE("T3: concurrent and repeated close() calls tear down once and return only after the teardown") {
    std::string log;
    FakeDevice device(nullptr, log);
    const auto result = closeConcurrently(device, 8);
    REQUIRE(result.rethrown == 0);
    REQUIRE(result.otherErrors == 0);
    REQUIRE(result.returnedEarly == 0);
    REQUIRE(device.isClosed());
    REQUIRE_NOTHROW(device.close());
    REQUIRE(device.closeImplCalls == 1);
}

TEST_CASE("T4: a non-std::exception throw is caught by the destructor and rethrown by close() after the teardown") {
    const auto throwInt = []() { throw 42; };
    std::string log;
    { FakeDevice device(throwInt, log); }
    REQUIRE(log == "unknown exception");

    FakeDevice device(throwInt, log);
    int thrown = 0;
    try {
        device.close();
    } catch(int value) {
        thrown = value;
    }
    REQUIRE(thrown == 42);
    REQUIRE(device.isClosed());
    REQUIRE(device.teardownDone);
    REQUIRE_FALSE(device.watchdogThread.joinable());
    REQUIRE_FALSE(device.telemetryThread.joinable());
}

TEST_CASE("T5: close() from a callback thread skips the self-join and the destructor joins that thread") {
    std::string log;
    std::atomic<bool> closeThrew{false};
    std::promise<void> started;
    std::promise<void> closeReturned;
    {
        FakeDevice device(nullptr, log);
        device.callbackThread = std::thread([&device, &closeThrew, &closeReturned, startedFuture = started.get_future()]() {
            startedFuture.wait();  // callbackThread is assigned before close() reads it
            try {
                device.close();  // A self-join would throw std::errc::resource_deadlock_would_occur
            } catch(...) {
                closeThrew = true;
            }
            closeReturned.set_value();
        });
        started.set_value();
        closeReturned.get_future().wait();
        REQUIRE(device.isClosed());
        REQUIRE(device.callbackThread.joinable());  // close() left the calling thread to the destructor
    }  // Destroyed on another thread: ~FakeDevice() joins callbackThread, or the std::thread member would call std::terminate()
    REQUIRE_FALSE(closeThrew);
    REQUIRE(log.empty());
}

TEST_CASE("T6: concurrent close() calls when closeImpl() throws: the first caller rethrows, the others wait and return normally") {
    std::string log;
    FakeDevice device(ioError, log);
    const auto result = closeConcurrently(device, 8);
    REQUIRE(result.rethrown == 1);
    REQUIRE(result.otherErrors == 0);
    REQUIRE(result.returnedEarly == 0);
    REQUIRE(device.isClosed());
    REQUIRE_FALSE(device.watchdogThread.joinable());
    REQUIRE_FALSE(device.telemetryThread.joinable());
    REQUIRE_NOTHROW(device.close());
    REQUIRE(device.closeImplCalls == 1);
}

TEST_CASE("TeardownErrors runs every step, logs expected errors and rethrows the first unexpected one") {
    dai::detail::TeardownErrors errors;
    std::vector<std::string> steps;
    std::string logged;
    errors.runBestEffort(ioError, [&](const char* what) { logged = what; });
    errors.run([&]() { throw std::runtime_error("first"); });
    errors.run([&]() { steps.emplace_back("after first"); });
    errors.run([&]() { throw std::logic_error("second"); });
    errors.run([&]() { steps.emplace_back("after second"); });
    REQUIRE(logged.find("Device already closed or disconnected") != std::string::npos);
    REQUIRE(steps == std::vector<std::string>{"after first", "after second"});
    REQUIRE_THROWS_WITH(errors.rethrow(), "first");
    REQUIRE_NOTHROW(errors.rethrow());
}

TEST_CASE("runBestEffort() keeps a non-std::exception throw out of rethrow()") {
    dai::detail::TeardownErrors errors;
    std::string logged;
    errors.runBestEffort([]() { throw 42; }, [&](const char* what) { logged = what; });
    REQUIRE(logged == "unknown exception");
    REQUIRE_NOTHROW(errors.rethrow());
}

TEST_CASE("A throwing log callback neither escapes nor becomes the first exception") {
    dai::detail::TeardownErrors errors;
    errors.runBestEffort(ioError, throwingLog);
    errors.runBestEffort([]() { throw 42; }, throwingLog);
    REQUIRE_NOTHROW(errors.rethrow());

    errors.runBestEffort(ioError, throwingLog);
    errors.run([]() { throw std::runtime_error("first"); });
    REQUIRE_THROWS_WITH(errors.rethrow(), "first");

    REQUIRE_NOTHROW(dai::detail::closeNoexcept(ioError, throwingLog));
    REQUIRE_NOTHROW(dai::detail::closeNoexcept([]() { throw 42; }, throwingLog));
}

TEST_CASE("The helpers accept mutable callables") {
    int steps = 0;
    dai::detail::TeardownErrors errors;
    errors.run([&steps, calls = 0]() mutable { steps += ++calls; });
    dai::detail::TeardownErrors::runBestEffort([&steps, calls = 0]() mutable { steps += ++calls; }, [](const char*) {});
    std::mutex mtx;
    bool closed = false;
    dai::detail::closeOnce(mtx, closed, [&steps, calls = 0]() mutable { steps += ++calls; }, [&steps, calls = 0]() mutable { steps += ++calls; });
    dai::detail::closeNoexcept([&steps, calls = 0]() mutable { steps += ++calls; }, [](const char*) {});
    REQUIRE(steps == 5);
    REQUIRE(closed);
}
