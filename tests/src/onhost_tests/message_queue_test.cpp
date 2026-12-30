#include <atomic>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <depthai/pipeline/MessageQueue.hpp>
#include <depthai/pipeline/ThreadedHostNode.hpp>
#include <depthai/pipeline/datatype/ADatatype.hpp>
#include <depthai/utility/PipelineEventDispatcher.hpp>
#include <memory>
#include <thread>

#include "depthai/depthai.hpp"

using namespace dai;

TEST_CASE("MessageQueue - Name and properties", "[MessageQueue]") {
    std::string queueName = "TestQueue";
    MessageQueue queue(queueName, 10, false);

    // Test getName
    REQUIRE(queue.getName() == queueName);

    // Test getMaxSize
    REQUIRE(queue.getMaxSize() == 10);

    // Test getBlocking and setBlocking
    REQUIRE_FALSE(queue.getBlocking());
    queue.setBlocking(true);
    REQUIRE(queue.getBlocking());

    // Test setMaxSize
    queue.setMaxSize(20);
    REQUIRE(queue.getMaxSize() == 20);
}

TEST_CASE("Pipeline event dispatcher tests", "[MessageQueue]") {
    class TestNode : public dai::node::CustomThreadedNode<TestNode> {
       public:
        void run() override {
            while(isRunning()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }

        utility::PipelineEventDispatcherInterface* getPipelineEventDispatcher() {
            return pipelineEventDispatcher.get();
        }
    };
    class EventNode : public dai::node::CustomThreadedNode<EventNode> {
       public:
        Input input{*this, {"input", DEFAULT_GROUP, false, 32, {{{DatatypeEnum::PipelineEvent, false}}}, DEFAULT_WAIT_FOR_MESSAGE}};
        Output output{*this, {"output", DEFAULT_GROUP, {{{DatatypeEnum::PipelineEvent, false}}}}};

        void run() override {
            while(isRunning()) {
                output.send(input.get<dai::PipelineEvent>());
            }
        }
    };

    // Create pipeline
    dai::Pipeline pipeline(false);

    auto testNode = pipeline.create<TestNode>();
    auto eventNode = pipeline.create<EventNode>();

    testNode->pipelineEventOutput.link(eventNode->input);

    auto outputQueue = eventNode->output.createOutputQueue(10);

    MessageQueue queue("test", 3, true, testNode->getPipelineEventDispatcher());

    pipeline.start();

    testNode->getPipelineEventDispatcher()->sendEvents = true;

    queue.send(std::make_shared<dai::Buffer>());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    {
        auto events = outputQueue->getAll();
        REQUIRE(events.size() == 1);
        auto event = std::dynamic_pointer_cast<dai::PipelineEvent>(events[0]);
        REQUIRE(event != nullptr);
        REQUIRE(event->nodeId == testNode->id);
        REQUIRE(event->queueSize == 1);
        REQUIRE(event->source == "test");
        REQUIRE(event->status == dai::PipelineEvent::Status::SUCCESS);
        REQUIRE(event->type == dai::PipelineEvent::Type::INPUT);
        REQUIRE(event->interval == dai::PipelineEvent::Interval::NONE);
    }

    queue.send(std::make_shared<dai::Buffer>());
    queue.send(std::make_shared<dai::Buffer>());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    {
        auto events = outputQueue->getAll();
        REQUIRE(events.size() == 2);
        auto event = std::dynamic_pointer_cast<dai::PipelineEvent>(events[1]);
        REQUIRE(event != nullptr);
        REQUIRE(event->queueSize == 3);
    }

    queue.trySend(std::make_shared<dai::Buffer>());
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    {
        auto events = outputQueue->getAll();
        REQUIRE(events.size() == 2);
        auto event1 = std::dynamic_pointer_cast<dai::PipelineEvent>(events[0]);
        REQUIRE(event1 != nullptr);
        REQUIRE(event1->queueSize == 3);
        REQUIRE(event1->source == "test");
        REQUIRE(event1->status == dai::PipelineEvent::Status::BLOCKED);
        REQUIRE(event1->type == dai::PipelineEvent::Type::INPUT);
        REQUIRE(event1->interval == dai::PipelineEvent::Interval::NONE);
        auto event2 = std::dynamic_pointer_cast<dai::PipelineEvent>(events[1]);
        REQUIRE(event2 != nullptr);
        REQUIRE(event2->queueSize == 3);
        REQUIRE(event2->source == "test");
        REQUIRE(event2->status == dai::PipelineEvent::Status::CANCELLED);
        REQUIRE(event2->type == dai::PipelineEvent::Type::INPUT);
        REQUIRE(event2->interval == dai::PipelineEvent::Interval::NONE);
    }

    auto _ = queue.get();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    {
        auto events = outputQueue->getAll();
        REQUIRE(events.size() == 2);
        auto event1 = std::dynamic_pointer_cast<dai::PipelineEvent>(events[0]);
        REQUIRE(event1 != nullptr);
        REQUIRE(event1->source == "test");
        REQUIRE(event1->type == dai::PipelineEvent::Type::INPUT);
        REQUIRE(event1->interval == dai::PipelineEvent::Interval::START);
        auto event2 = std::dynamic_pointer_cast<dai::PipelineEvent>(events[1]);
        REQUIRE(event2 != nullptr);
        REQUIRE(event2->queueSize.value() == 2);
        REQUIRE(event2->source == "test");
        REQUIRE(event2->type == dai::PipelineEvent::Type::INPUT);
        REQUIRE(event2->interval == dai::PipelineEvent::Interval::END);
    }
}

TEST_CASE("MessageQueue - A callback can remove itself", "[MessageQueue]") {
    MessageQueue queue(10);
    int calls = 0;
    int otherCalls = 0;
    MessageQueue::CallbackId id = 0;
    id = queue.addCallback([&]() {
        ++calls;
        REQUIRE(queue.removeCallback(id));
    });
    queue.addCallback([&]() { ++otherCalls; });
    int lateCalls = 0;
    bool added = false;
    queue.addCallback([&]() {
        if(added) return;
        added = true;
        queue.addCallback([&]() { ++lateCalls; });
    });

    queue.send(std::make_shared<ADatatype>());
    REQUIRE(lateCalls == 0);
    queue.send(std::make_shared<ADatatype>());
    REQUIRE(lateCalls == 1);

    REQUIRE(calls == 1);
    REQUIRE(otherCalls == 2);
    REQUIRE_FALSE(queue.removeCallback(id));
}

TEST_CASE("MessageQueue - removeCallback waits for a callback that runs on another thread", "[MessageQueue]") {
    MessageQueue queue(10);
    std::atomic<bool> entered{false};
    std::atomic<bool> finished{false};
    const auto id = queue.addCallback([&]() {
        entered = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        finished = true;
    });
    std::thread sender([&]() { queue.send(std::make_shared<ADatatype>()); });
    while(!entered) std::this_thread::yield();

    const bool removed = queue.removeCallback(id);
    const bool finishedBeforeReturn = finished;
    sender.join();
    REQUIRE(removed);
    REQUIRE(finishedBeforeReturn);
}
