#include <catch2/catch_all.hpp>
#include <chrono>
#include <future>
#include <thread>
#include <vector>

#include "depthai/utility/LockingQueue.hpp"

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
