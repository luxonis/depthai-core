#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <stdexcept>
#include <vector>

#include "depthai/utility/VectorMemory.hpp"
#include "pipeline/MemoryPool.hpp"

using dai::Memory;
using dai::VectorMemory;
using dai::gate::MAX_LENT_BUFFERS;
using dai::gate::MemoryPool;

namespace {

constexpr std::size_t BUFFER_SIZE = 64;

struct CountingPool {
    explicit CountingPool(std::size_t numBuffers)
        : pool(std::make_shared<MemoryPool>(numBuffers, BUFFER_SIZE, [this](std::size_t size) {
              ++allocations;
              return std::make_shared<VectorMemory>(std::vector<std::uint8_t>(size));
          })) {}

    int allocations = 0;
    std::shared_ptr<MemoryPool> pool;
};

bool lend(const std::shared_ptr<Memory>& memory) {
    return std::get_deleter<MemoryPool::Lease>(memory)->lend();
}

}  // namespace

TEST_CASE("A buffer is free again when nothing uses its memory") {
    CountingPool test(1);
    auto memory = test.pool->get();
    auto view = memory;

    memory.reset();
    CHECK(test.pool->tryGet() == nullptr);

    view.reset();
    CHECK(test.pool->tryGet() != nullptr);
    CHECK(test.allocations == 1);
}

TEST_CASE("Another buffer takes the place of a lent one") {
    CountingPool test(2);
    const auto first = test.pool->get();
    const auto second = test.pool->get();
    REQUIRE(test.pool->tryGet() == nullptr);

    REQUIRE(lend(first));
    REQUIRE(lend(first));
    const auto third = test.pool->tryGet();
    REQUIRE(third != nullptr);
    CHECK(third != first);
    CHECK(third != second);
    CHECK(test.pool->tryGet() == nullptr);
}

TEST_CASE("The app gets a limited number of buffers") {
    CountingPool test(2);
    std::vector<std::shared_ptr<Memory>> kept;
    for(std::size_t i = 0; i < MAX_LENT_BUFFERS; ++i) {
        kept.push_back(test.pool->get());
        REQUIRE(lend(kept.back()));
    }

    const auto next = test.pool->get();
    CHECK_FALSE(lend(next));

    kept.pop_back();
    CHECK(lend(next));
}

TEST_CASE("The pool grows only by the buffers that the app has at once") {
    CountingPool test(2);
    {
        std::vector<std::shared_ptr<Memory>> kept;
        for(int i = 0; i < 5; ++i) {
            kept.push_back(test.pool->get());
            REQUIRE(lend(kept.back()));
        }
    }
    CHECK(test.allocations == 5);

    for(int i = 0; i < 50; ++i) REQUIRE(lend(test.pool->get()));
    CHECK(test.allocations == 5);

    const auto first = test.pool->tryGet();
    const auto second = test.pool->tryGet();
    CHECK(second != nullptr);
    CHECK(test.pool->tryGet() == nullptr);
}

TEST_CASE("get() waits for a buffer") {
    CountingPool test(1);
    auto memory = test.pool->get();
    auto next = std::async(std::launch::async, [&test] { return test.pool->get(); });
    CHECK(next.wait_for(std::chrono::milliseconds(50)) == std::future_status::timeout);

    SECTION("that returns") {
        memory.reset();
    }
    SECTION("that takes the place of a lent one") {
        lend(memory);
    }
    CHECK(next.get() != nullptr);
}

TEST_CASE("A buffer can outlive its pool") {
    CountingPool test(2);
    const auto memory = test.pool->get();
    memory->getData()[0] = 42;

    test.pool.reset();
    CHECK(lend(memory));
    CHECK(memory->getData()[0] == 42);
}

TEST_CASE("Each use of a buffer starts with its full size") {
    CountingPool test(1);
    test.pool->get()->setSize(1);
    CHECK(test.pool->get()->getSize() == BUFFER_SIZE);
}

TEST_CASE("A pool without buffers is an error") {
    CHECK_THROWS_AS(CountingPool(0), std::invalid_argument);
}
