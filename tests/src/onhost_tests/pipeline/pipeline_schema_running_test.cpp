#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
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

namespace {

class FrozenPropertiesProbe : public dai::node::AprilTag {
   public:
    static std::shared_ptr<FrozenPropertiesProbe> create() {
        auto node = std::shared_ptr<FrozenPropertiesProbe>(new FrozenPropertiesProbe());
        node->buildInternal();
        return node;
    }

    Properties& getProperties() override {
        if(runStarted.load(std::memory_order_acquire)) {
            callsWhileRunning.fetch_add(1, std::memory_order_relaxed);
        } else {
            callsBeforeRun.fetch_add(1, std::memory_order_relaxed);
        }
        return dai::node::AprilTag::getProperties();
    }

    void run() override {
        {
            std::lock_guard<std::mutex> lock(mtx);
            runStarted.store(true, std::memory_order_release);
        }
        cv.notify_all();
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this]() { return !isRunning(); });
    }

    void stop() override {
        dai::node::AprilTag::stop();
        cv.notify_all();
    }

    void waitUntilRunning() {
        std::unique_lock<std::mutex> lock(mtx);
        cv.wait(lock, [this]() { return runStarted.load(std::memory_order_acquire); });
    }

    std::atomic<bool> runStarted{false};
    std::atomic<int> callsBeforeRun{0};
    std::atomic<int> callsWhileRunning{0};

   private:
    std::mutex mtx;
    std::condition_variable cv;
};

}  // namespace

TEST_CASE("Pipeline freezes schema before host node threads start and skips getProperties while running", "[onhost]") {
    dai::Pipeline pipeline(false);
    auto node = FrozenPropertiesProbe::create();
    pipeline.add(node);
    node->setRunOnHost(true);

    pipeline.start();
    node->waitUntilRunning();

    CHECK(node->callsBeforeRun.load() > 0);
    CHECK(node->callsWhileRunning.load() == 0);

    for(const auto format : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK}) {
        for(const bool includeDebugging : {false, true}) {
            const auto schema = pipeline.getPipelineSchema(format, includeDebugging);
            REQUIRE(schema.nodes.count(node->id) == 1);
            CHECK(schema.nodes.at(node->id).name == dai::node::AprilTag::NAME);
        }
    }

    dai::PipelineSchema serializedSchema;
    dai::Assets assets;
    std::vector<std::uint8_t> storage;
    pipeline.serialize(serializedSchema, assets, storage);
    const auto jsonSchema = pipeline.serializeToJson(false);
    REQUIRE(jsonSchema.contains("pipeline"));

    dai::GlobalProperties updatedGlobal = pipeline.getGlobalProperties();
    updatedGlobal.pipelineName = "frozen-check";
    pipeline.setGlobalProperties(updatedGlobal);
    CHECK(pipeline.getPipelineSchema().globalProperties.pipelineName == std::optional<std::string>{"frozen-check"});

    CHECK(node->callsWhileRunning.load() == 0);

    pipeline.stop();
    pipeline.wait();

    node->runStarted.store(false, std::memory_order_release);
    const int beforeAfterStop = node->callsBeforeRun.load();
    const auto postStopSchema = pipeline.getPipelineSchema();
    REQUIRE(postStopSchema.nodes.count(node->id) == 1);
    CHECK(node->callsBeforeRun.load() > beforeAfterStop);
}
