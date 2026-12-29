#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

#include "depthai/utility/LockingQueue.hpp"
#include "utility/CallbackRegistry.hpp"

TEST_CASE("LockingQueue - callbacks can use the queue", "[LockingQueue][callback]") {
    dai::LockingQueue<int> queue(2, true);

    size_t sizeAfterPush = 0;
    REQUIRE(queue.push(1, [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::SUCCESS) sizeAfterPush = queue.getSize();
    }));
    REQUIRE(sizeAfterPush == 1);
    REQUIRE(queue.push(2));

    bool fullWhenCancelled = false;
    REQUIRE_FALSE(queue.tryWaitAndPush(3, std::chrono::milliseconds(10), [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::CANCELLED) fullWhenCancelled = queue.isFull();
    }));
    REQUIRE(fullWhenCancelled);

    std::vector<int> values;
    std::vector<unsigned> sizes;
    REQUIRE(queue.consumeAll([&](int& value) {
        values.push_back(value);
        sizes.push_back(queue.getSize());
    }));
    REQUIRE(values == std::vector<int>{1, 2});
    REQUIRE(sizes == std::vector<unsigned>{0, 0});
}

TEST_CASE("LockingQueue - a waiting reader gets the item while the push callback runs", "[LockingQueue][callback]") {
    dai::LockingQueue<int> queue(2, true);
    std::promise<int> popped;
    auto poppedValue = popped.get_future();
    std::thread reader([&]() {
        int value = 0;
        if(queue.waitAndPop(value)) popped.set_value(value);
    });

    bool readerGotItemDuringCallback = false;
    REQUIRE(queue.push(7, [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::SUCCESS) readerGotItemDuringCallback = poppedValue.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    }));
    reader.join();

    REQUIRE(readerGotItemDuringCallback);
    REQUIRE(poppedValue.get() == 7);
}

TEST_CASE("CallbackRegistry - a callback can remove itself", "[CallbackRegistry][callback]") {
    dai::utility::CallbackRegistry<int> registry;
    int calls = 0;
    bool removed = false;
    int id = -1;
    id = registry.add([&](int) {
        calls++;
        removed = registry.remove(id);
    });

    registry.forEach([](const std::function<void(int)>& callback) { callback(1); });
    registry.forEach([](const std::function<void(int)>& callback) { callback(2); });

    REQUIRE(removed);
    REQUIRE(calls == 1);
    REQUIRE(registry.empty());
}

TEST_CASE("CallbackRegistry - remove waits for a call on another thread", "[CallbackRegistry][callback]") {
    dai::utility::CallbackRegistry<int> registry;
    std::promise<void> started;
    std::promise<void> release;
    auto released = release.get_future().share();
    std::atomic<bool> finished{false};
    int id = registry.add([&](int) {
        started.set_value();
        released.wait();
        finished = true;
    });

    std::thread caller([&]() { registry.forEach([](const std::function<void(int)>& callback) { callback(1); }); });
    started.get_future().wait();
    auto removed = std::async(std::launch::async, [&]() { return registry.remove(id); });
    REQUIRE(removed.wait_for(std::chrono::milliseconds(200)) == std::future_status::timeout);
    release.set_value();
    REQUIRE(removed.get());
    REQUIRE(finished);
    caller.join();
}
