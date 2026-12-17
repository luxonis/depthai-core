#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <future>
#include <thread>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utilities/FpsRegulator.hpp"

TEST_CASE("FPS regulator stops without incoming frames") {
    dai::MessageQueue output(4, false);
    dai::gate::FpsRegulator regulator(10.f, 8.f, &output, nullptr);
    regulator.run();
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const auto start = std::chrono::steady_clock::now();
    regulator.stop();
    REQUIRE(std::chrono::steady_clock::now() - start < std::chrono::seconds(1));
    REQUIRE(regulator.inQueue.isClosed());
    REQUIRE_NOTHROW(regulator.stop());
}

TEST_CASE("FPS regulator stops after its input drains") {
    dai::MessageQueue output(4, false);
    dai::gate::FpsRegulator regulator(10.f, 8.f, &output, nullptr);
    auto frame = std::make_shared<dai::ImgFrame>();
    regulator.run();
    regulator.inQueue.send(frame);
    bool timedOut = false;
    auto received = output.get(std::chrono::seconds(1), timedOut);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    regulator.stop();
    REQUIRE_FALSE(timedOut);
    REQUIRE(received == frame);
}

TEST_CASE("FPS regulator handles queues closed during shutdown") {
    dai::MessageQueue output(4, false);
    dai::gate::FpsRegulator regulator(10.f, 8.f, &output, nullptr);
    SECTION("input closed before worker starts") {
        regulator.stop();
        regulator.run();
    }
    SECTION("output closed before delivery") {
        output.close();
        regulator.inQueue.send(std::make_shared<dai::ImgFrame>());
        regulator.run();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    REQUIRE_NOTHROW(regulator.stop());
}

TEST_CASE("FPS regulator releases its producer when downstream closes") {
    dai::MessageQueue output(4, false);
    dai::gate::FpsRegulator regulator(10.f, 8.f, &output, nullptr);
    auto frame = std::make_shared<dai::ImgFrame>();
    regulator.inQueue.setMaxSize(1);
    regulator.inQueue.send(frame);
    auto producer = std::async(std::launch::async, [&] {
        try {
            while(true) regulator.inQueue.send(frame);
        } catch(const dai::MessageQueue::QueueException&) {
            return;
        }
    });
    const auto beforeClosure = producer.wait_for(std::chrono::milliseconds(20));
    output.close();
    regulator.run();
    const auto afterClosure = producer.wait_for(std::chrono::seconds(1));
    const bool inputClosed = regulator.inQueue.isClosed();
    regulator.stop();
    producer.get();
    REQUIRE(beforeClosure == std::future_status::timeout);
    REQUIRE(afterClosure == std::future_status::ready);
    REQUIRE(inputClosed);
    REQUIRE_THROWS_AS(regulator.inQueue.send(frame), dai::MessageQueue::QueueException);
}
