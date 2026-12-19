#include <catch2/catch_all.hpp>
#include <chrono>
#include <memory>
#include <thread>

#include "depthai/depthai.hpp"

class Producer : public dai::NodeCRTP<dai::node::ThreadedHostNode, Producer> {
   public:
    constexpr static const char* NAME = "Producer";
    Output out{*this, {"out", DEFAULT_GROUP, {{{dai::DatatypeEnum::Buffer, true}}}}};
    void run() override {
        while(mainLoop()) {
            out.send(std::make_shared<dai::Buffer>());
        }
    }
};

class Consumer : public dai::NodeCRTP<dai::node::ThreadedHostNode, Consumer> {
   public:
    constexpr static const char* NAME = "Consumer";
    Input in{*this, {"in", DEFAULT_GROUP, false, 1, {{{dai::DatatypeEnum::Buffer, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};
    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
};

TEST_CASE("getPipelineSchema and getInputs while host nodes send messages", "[onhost]") {
    dai::Pipeline pipeline(false);
    auto producer = pipeline.create<Producer>();
    auto consumer = pipeline.create<Consumer>();
    producer->out.link(consumer->in);

    pipeline.start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    size_t schemas = 0;
    do {
        const auto schema = pipeline.getPipelineSchema(dai::SerializationType::JSON, false);
        REQUIRE(schema.nodes.size() == 2);
        REQUIRE(consumer->getInputs().size() == 1);
        ++schemas;
    } while(std::chrono::steady_clock::now() < deadline);
    pipeline.stop();
    pipeline.wait();
    REQUIRE(schemas > 0);
}
