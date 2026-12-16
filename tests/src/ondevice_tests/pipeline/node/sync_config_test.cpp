// SyncConfig and Sync::inputConfig. CMake builds this file twice: sync_config_test runs the Sync node on the host
// (no device needed), and sync_config_device_test (SYNC_CONFIG_TEST_DEVICE) runs it on an RVC2 or RVC4 device.
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/StreamMessageParser.hpp"

namespace {
#ifdef SYNC_CONFIG_TEST_DEVICE
constexpr bool TEST_ON_DEVICE = true;
#else
constexpr bool TEST_ON_DEVICE = false;
#endif

using namespace std::chrono_literals;

constexpr auto FRAME_PERIOD = 200ms;

// Sends pairs of buffers to a Sync node: a "left" buffer at 1 s + i * FRAME_PERIOD and a "right" buffer offset later.
// Both host and device timestamps are set, so the test does not depend on the timestamp source of the node.
class SyncHarness {
   public:
    explicit SyncHarness(dai::Pipeline& pipeline) {
        sync = pipeline.create<dai::node::Sync>();
        sync->setRunOnHost(!TEST_ON_DEVICE);
        left = sync->inputs["left"].createInputQueue();
        right = sync->inputs["right"].createInputQueue();
        config = sync->inputConfig.createInputQueue();
        out = sync->out.createOutputQueue(8, false);
    }

    void sendPair(std::chrono::milliseconds offset) {
        const auto base = std::chrono::steady_clock::time_point{} + 1s + pairIndex * FRAME_PERIOD;
        left->send(makeBuffer(pairIndex * 2, base));
        right->send(makeBuffer(pairIndex * 2 + 1, base + offset));
        ++pairIndex;
    }

    // Sends pairs until the node outputs a group; nullptr if no group arrives after maxPairs pairs
    std::shared_ptr<dai::MessageGroup> sendPairsUntilGroup(std::chrono::milliseconds offset, int maxPairs) {
        for(int i = 0; i < maxPairs; ++i) {
            sendPair(offset);
            bool timedOut = false;
            auto group = out->get<dai::MessageGroup>(200ms, timedOut);
            if(!timedOut && group != nullptr) return group;
        }
        return nullptr;
    }

    // std::nullopt leaves the field of the config unset
    void sendConfig(std::optional<std::chrono::nanoseconds> threshold, std::optional<int32_t> attempts) {
        auto msg = std::make_shared<dai::SyncConfig>();
        if(threshold.has_value()) msg->setSyncThreshold(*threshold);
        if(attempts.has_value()) msg->setSyncAttempts(*attempts);
        config->send(msg);
    }

    // Lets the configs sent before reach the node (on device they travel on their own stream) and the node finish the
    // groups that it started before them, then drops those groups
    void settle() {
        std::this_thread::sleep_for(500ms);
        out->tryGetAll<dai::MessageGroup>();
    }

    std::shared_ptr<dai::node::Sync> sync;
    std::shared_ptr<dai::InputQueue> left;
    std::shared_ptr<dai::InputQueue> right;
    std::shared_ptr<dai::InputQueue> config;
    std::shared_ptr<dai::MessageQueue> out;

   private:
    static std::shared_ptr<dai::Buffer> makeBuffer(int64_t sequenceNum, std::chrono::steady_clock::time_point timestamp) {
        auto buffer = std::make_shared<dai::Buffer>();
        buffer->setSequenceNum(sequenceNum);
        buffer->setTimestamp(timestamp);
        buffer->setTimestampDevice(timestamp);
        return buffer;
    }

    int64_t pairIndex = 0;
};

// Exact: the node and the transport keep the timestamps of the buffers, which the threshold boundary check relies on
std::chrono::nanoseconds groupSpread(dai::MessageGroup& group) {
    auto left = group.get<dai::Buffer>("left");
    auto right = group.get<dai::Buffer>("right");
    REQUIRE(left != nullptr);
    REQUIRE(right != nullptr);
    const auto diff = left->getTimestampDevice() - right->getTimestampDevice();
    return std::chrono::abs(std::chrono::duration_cast<std::chrono::nanoseconds>(diff));
}

// Pair index of the left message minus the one of the right message: 0 when both come from the same pair
int64_t pairOffset(dai::MessageGroup& group) {
    return group.get<dai::Buffer>("left")->getSequenceNum() / 2 - group.get<dai::Buffer>("right")->getSequenceNum() / 2;
}

bool isOnePair(dai::MessageGroup& group) {
    return pairOffset(group) == 0;
}
}  // namespace

TEST_CASE("SyncConfig serialization roundtrip", "[sync-config]") {
    // A field that is not set must stay unset: the node keeps its value then
    const bool setAttempts = GENERATE(true, false);
    CAPTURE(setAttempts);
    auto config = std::make_shared<dai::SyncConfig>();
    config->setSyncThreshold(std::chrono::microseconds(12345));
    if(setAttempts) config->setSyncAttempts(7);
    config->setSequenceNum(42);
    config->setTimestamp(std::chrono::steady_clock::now());
    std::shared_ptr<dai::SyncConfig> result;
    if(TEST_ON_DEVICE) {
        dai::Pipeline pipeline;
        auto gate = pipeline.create<dai::node::Gate>();
        auto input = gate->input.createInputQueue();
        auto output = gate->output.createOutputQueue();
        pipeline.start();
        input->send(config);
        bool timedOut = false;
        result = output->get<dai::SyncConfig>(std::chrono::seconds(5), timedOut);
        REQUIRE_FALSE(timedOut);
    } else {
        result = std::dynamic_pointer_cast<dai::SyncConfig>(dai::StreamMessageParser::parseMessage(dai::StreamMessageParser::serializeMetadata(config)));
    }
    REQUIRE(result != nullptr);
    REQUIRE(result->getSyncThreshold() == std::chrono::microseconds(12345));
    REQUIRE(result->syncThresholdNs == 12345000);
    if(setAttempts) {
        REQUIRE(result->getSyncAttempts() == 7);
    } else {
        REQUIRE_FALSE(result->getSyncAttempts().has_value());
    }
    REQUIRE(result->getSequenceNum() == 42);
    REQUIRE(result->getTimestamp() == config->getTimestamp());
}

TEST_CASE("A default SyncConfig sets no field", "[sync-config]") {
    dai::SyncConfig config;
    REQUIRE_FALSE(config.getSyncThreshold().has_value());
    REQUIRE_FALSE(config.getSyncAttempts().has_value());
    REQUIRE(config.getDatatype() == dai::DatatypeEnum::SyncConfig);
    REQUIRE(dai::isDatatypeSubclassOf(dai::DatatypeEnum::Buffer, dai::DatatypeEnum::SyncConfig));
}

TEST_CASE("Sync applies SyncConfig while the pipeline runs", "[sync-config]") {
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    SyncHarness harness(pipeline);
    harness.sync->setSyncThreshold(1ms);
    harness.sync->setSyncAttempts(-1);
    pipeline.start();

    // 1 ms startup threshold: pairs 50 ms apart never synchronize, the node only replaces messages
    for(int i = 0; i < 5; ++i) harness.sendPair(50ms);
    bool timedOut = false;
    auto group = harness.out->get<dai::MessageGroup>(500ms, timedOut);
    REQUIRE(timedOut);

    // A larger threshold lets the same pairs through, also while the node waits for a match
    harness.sendConfig(60ms, -1);
    group = harness.sendPairsUntilGroup(50ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 50ms);
    REQUIRE(isOnePair(*group));

    // Attempts 0: the node sends a group as soon as it has a message from each input, although 100 ms is above the
    // threshold. The queues have no common order, so the config can still arrive after the first comparison: the node
    // has then replaced left k with left k+1, sends it with right k, and keeps that offset of one pair. A replacement
    // per group would grow the offset instead, so two groups with the same offset show that the node replaces nothing.
    harness.sendConfig(1ms, 0);
    harness.settle();
    group = harness.sendPairsUntilGroup(100ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 100ms);
    const auto offset = pairOffset(*group);
    REQUIRE((offset == 0 || offset == 1));
    group = harness.sendPairsUntilGroup(100ms, 3);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 100ms);
    REQUIRE(pairOffset(*group) == offset);

    // Invalid configs are ignored. The base of 100 ms does not synchronize 100 ms pairs: in sync means a difference below
    // the threshold. Each invalid config would let groups out if the node applied it: (0, 0) and (-1 ms, 0) send at once
    // with attempts 0, and the 200 ms threshold of (200 ms, -2) matches the pairs. Four configs fill the inputConfig queue
    // (size 4, non-blocking): a fifth would drop the base
    harness.sendConfig(100ms, -1);
    harness.sendConfig(0ms, 0);
    harness.sendConfig(-1ms, 0);
    harness.sendConfig(200ms, -2);
    harness.settle();
    for(int i = 0; i < 3; ++i) harness.sendPair(100ms);
    group = harness.out->get<dai::MessageGroup>(500ms, timedOut);
    REQUIRE(timedOut);

    // The node keeps the 100 ms of the base, not the 1 ms of the start or the 10 ms default: 50 ms pairs synchronize
    group = harness.sendPairsUntilGroup(50ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 50ms);
    REQUIRE(isOnePair(*group));
    // Also in the next group: the node keeps an applied config, it does not return to the values of the start
    group = harness.sendPairsUntilGroup(50ms, 3);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 50ms);
    REQUIRE(isOnePair(*group));

    // A valid config after them still applies. settle() drops the groups of the 50 ms pairs; no settle() follows the
    // config, so it can arrive after a comparison, and the node then sends left k+1 with right k, also 100 ms apart: no
    // one-pair check
    harness.settle();
    harness.sendConfig(200ms, -1);
    group = harness.sendPairsUntilGroup(100ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 100ms);
}

TEST_CASE("Sync keeps the value of a field that a SyncConfig does not set", "[sync-config]") {
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    SyncHarness harness(pipeline);
    harness.sync->setSyncThreshold(1ms);
    harness.sync->setSyncAttempts(0);
    pipeline.start();

    // Only the threshold: the attempts stay 0, so 100 ms pairs, above the 60 ms threshold, still come out at once.
    // Attempts reset to -1 would hold them back.
    harness.sendConfig(60ms, std::nullopt);
    harness.settle();
    auto group = harness.sendPairsUntilGroup(100ms, 3);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 100ms);
    harness.settle();

    // Only the attempts: the 60 ms threshold stays. 100 ms pairs never synchronize, and 50 ms pairs do, which neither the
    // 1 ms of the start nor the 10 ms default allows
    harness.sendConfig(std::nullopt, -1);
    harness.settle();
    for(int i = 0; i < 3; ++i) harness.sendPair(100ms);
    bool timedOut = false;
    group = harness.out->get<dai::MessageGroup>(500ms, timedOut);
    REQUIRE(timedOut);
    group = harness.sendPairsUntilGroup(50ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 50ms);
    REQUIRE(isOnePair(*group));
}

TEST_CASE("Sync replaces at most syncAttempts messages", "[sync-config]") {
    // Both the value of the start (setSyncAttempts) and the one of a SyncConfig: the node replaces N messages, not N + 1
    const bool fromConfig = GENERATE(false, true);
    CAPTURE(fromConfig);
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    SyncHarness harness(pipeline);
    harness.sync->setSyncThreshold(1ms);
    harness.sync->setSyncAttempts(fromConfig ? -1 : 1);
    pipeline.start();
    if(fromConfig) {
        harness.sendConfig(1ms, 1);
        harness.settle();
    }

    // Pair k is 100 ms apart and never in sync. The node replaces the older message (left k with left k+1) once,
    // then sends left k+1 with right k.
    auto group = harness.sendPairsUntilGroup(100ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 100ms);
    REQUIRE(pairOffset(*group) == 1);
}

TEST_CASE("Sync applies the newest valid one of several queued SyncConfigs", "[sync-config]") {
    dai::Pipeline pipeline(TEST_ON_DEVICE);
    SyncHarness harness(pipeline);
    harness.sync->setSyncThreshold(1ms);
    pipeline.start();

    // The invalid config in the middle must not stop the node from applying the valid one after it
    harness.sendConfig(1ms, 0);
    harness.sendConfig(0ms, -1);
    harness.sendConfig(60ms, -1);
    harness.settle();

    // With the last config the 50 ms pairs synchronize, and the 100 ms pairs never do; with the first, both would
    for(int i = 0; i < 4; ++i) harness.sendPair(100ms);
    bool timedOut = false;
    auto group = harness.out->get<dai::MessageGroup>(500ms, timedOut);
    REQUIRE(timedOut);
    group = harness.sendPairsUntilGroup(50ms, 10);
    REQUIRE(group != nullptr);
    REQUIRE(groupSpread(*group) == 50ms);
    REQUIRE(isOnePair(*group));
}
