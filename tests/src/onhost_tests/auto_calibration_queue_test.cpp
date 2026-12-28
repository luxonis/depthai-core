#include <catch2/catch_all.hpp>
#include <chrono>
#include <exception>
#include <future>
#include <memory>
#include <thread>
#include <utility>
#include <variant>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/AutoCalibration.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai::node {

struct AutoCalibrationTestAccess {
    struct Result {
        std::shared_ptr<CalibrationHandler> calibration;
        std::vector<std::pair<double, double>> coverages;
    };

    static Result recalibrate(AutoCalibration& node) {
        AutoCalibration::Report report;
        auto calibration = node.getNewCalibration(1, report);
        return {std::move(calibration), std::move(report.coveragesAcquired)};
    }

    static void runOnStart(AutoCalibration& node) {
        node.runOnStartMode(std::make_shared<CalibrationHandler>());
    }

    static void update(AutoCalibration& node, const CalibrationHandler& calibration = {}) {
        node.updateCalibrationProcess(std::make_shared<CalibrationHandler>(calibration));
    }

    static std::shared_ptr<MessageQueue> connect(AutoCalibration& node) {
        node.dynamicCalibration->calibrationOutput.link(node.dynamicCalibrationQueue);
        node.dynamicCalibration->coverageOutput.link(node.coverageQueue);
        node.dynamicCalibration->metricsOutput.link(node.metricsQueue);
        return node.dynamicCalibrationCommandQueue.createOutputQueue(4, false);
    }

    static void sendResult(AutoCalibration& node, const std::shared_ptr<DynamicCalibrationResult>& result) {
        node.dynamicCalibration->calibrationOutput.send(result);
    }

    static void sendCoverage(AutoCalibration& node, const std::shared_ptr<CoverageData>& coverage) {
        node.dynamicCalibration->coverageOutput.send(coverage);
    }

    static void sendMetrics(AutoCalibration& node, const std::shared_ptr<CalibrationMetrics>& metrics) {
        node.dynamicCalibration->metricsOutput.send(metrics);
    }

    static bool hasPendingResult(AutoCalibration& node) {
        return node.dynamicCalibrationQueue.has();
    }

    static AutoCalibrationProperties& properties(AutoCalibration& node) {
        return node.getProperties();
    }

    static bool dynamicCalibrationRunsOnHost(AutoCalibration& node) {
        return node.dynamicCalibration->runOnHost();
    }

    static DynamicCalibrationProperties& dynamicCalibrationProperties(AutoCalibration& node) {
        return node.dynamicCalibration->properties;
    }
};

}  // namespace dai::node

namespace {

using Access = dai::node::AutoCalibrationTestAccess;
using namespace std::chrono_literals;

class RecalibrationConsumer : public dai::node::AutoCalibration {
   public:
    RecalibrationConsumer() {
        // This test drives the calibration message protocol without a device or camera threads.
        initialConfig->dataConfidenceThreshold = 0.85f;
        initialConfig->maxImagesPerRecalibration = 2;
        buildInternal();
    }

    void run() override {
        try {
            completed.set_value(Access::recalibrate(*this));
        } catch(...) {
            completed.set_exception(std::current_exception());
        }
    }

    std::promise<Access::Result> completed;
};

class UpdateConsumer : public dai::node::AutoCalibration {
   public:
    UpdateConsumer() {
        initialConfig->dataConfidenceThreshold = 0.85f;
        initialConfig->validationSetSize = 2;
        initialConfig->maxIterations = 1;
        buildInternal();
    }

    void run() override {
        if(initialConfig->mode == dai::AutoCalibrationConfig::ON_START) {
            Access::runOnStart(*this);
        } else {
            // runContinuousMode() reads the calibration from a device before each update, so run the update it makes before it sleeps.
            Access::update(*this, calibration);
        }
    }

    dai::CalibrationHandler calibration;
};

template <typename Consumer>
struct ConsumerFixture {
    dai::Pipeline pipeline{false};
    std::shared_ptr<Consumer> consumer = std::make_shared<Consumer>();

    ConsumerFixture() {
        pipeline.add(consumer);
    }

    ~ConsumerFixture() {
        consumer->stop();
        consumer->wait();
    }
};

}  // namespace

TEST_CASE("AutoCalibration starts recalibration with fresh result and coverage messages", "[AutoCalibration]") {
    const auto stale = GENERATE(std::make_pair(false, false), std::make_pair(true, false), std::make_pair(false, true), std::make_pair(true, true));
    CAPTURE(stale.first, stale.second);

    ConsumerFixture<RecalibrationConsumer> fixture;
    auto& consumer = *fixture.consumer;
    auto commands = Access::connect(consumer);
    if(stale.first) {
        // Rejected validation LoadImage commands emit this result, while loadData consumes only coverage.
        Access::sendResult(consumer, std::make_shared<dai::DynamicCalibrationResult>("Image set skipped: markers not seen by two cameras"));
    }
    if(stale.second) {
        auto coverage = std::make_shared<dai::CoverageData>();
        coverage->coverageAcquired = 0.1f;
        coverage->dataAcquired = 0.2f;
        Access::sendCoverage(consumer, coverage);
    }

    auto completed = consumer.completed.get_future();
    consumer.start();
    bool timedOut = false;
    auto command = commands->get<dai::DynamicCalibrationControl>(5s, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(command != nullptr);
    REQUIRE(std::holds_alternative<dai::DynamicCalibrationControl::Commands::StartCalibration>(command->command));

    // Before sending the new pair, let the consumer either discard or consume the old result. Otherwise the
    // size-one nonblocking queue could overwrite it with the new result and hide the regression.
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while(Access::hasPendingResult(consumer) && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(1ms);
    }
    REQUIRE_FALSE(Access::hasPendingResult(consumer));

    auto coverage = std::make_shared<dai::CoverageData>();
    coverage->coverageAcquired = 0.75f;
    coverage->dataAcquired = 0.9f;
    Access::sendCoverage(consumer, coverage);

    dai::EepromData eeprom;
    eeprom.boardName = "fresh-calibration";
    dai::DynamicCalibrationResult::Data data;
    data.newCalibration = dai::CalibrationHandler(eeprom);
    data.dataConfidence = 1.0f;
    Access::sendResult(consumer, std::make_shared<dai::DynamicCalibrationResult>(data, "Calibration succeeded"));
    // A successful DynamicCalibration stops producing. No additional coverage will unblock a shifted consumer.
    const bool returned = completed.wait_for(5s) == std::future_status::ready;
    consumer.stop();
    consumer.wait();

    REQUIRE(returned);
    const auto result = completed.get();
    REQUIRE(result.calibration != nullptr);
    REQUIRE(result.calibration->getEepromData().boardName == "fresh-calibration");
    REQUIRE(result.coverages.size() == 1);
    REQUIRE(result.coverages.front().first == Catch::Approx(0.75f));
    REQUIRE(result.coverages.front().second == Catch::Approx(0.9f));
}

TEST_CASE("AutoCalibration resets the calibration data when an update finishes", "[AutoCalibration]") {
    using Commands = dai::DynamicCalibrationControl::Commands;
    const auto mode = GENERATE(dai::AutoCalibrationConfig::ON_START, dai::AutoCalibrationConfig::CONTINUOUS);
    const bool passes = GENERATE(true, false);
    CAPTURE(static_cast<int>(mode), passes);

    ConsumerFixture<UpdateConsumer> fixture;
    auto& consumer = *fixture.consumer;
    consumer.initialConfig->mode = mode;
    auto commands = Access::connect(consumer);
    const auto nextCommand = [&] {
        bool timedOut = false;
        auto command = commands->get<dai::DynamicCalibrationControl>(5s, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(command != nullptr);
        return command->command;
    };
    consumer.start();

    REQUIRE(std::holds_alternative<Commands::ResetData>(nextCommand()));
    for(int i = 0; i < consumer.initialConfig->validationSetSize; ++i) {
        REQUIRE(std::holds_alternative<Commands::LoadImage>(nextCommand()));
        Access::sendCoverage(consumer, std::make_shared<dai::CoverageData>());
    }
    REQUIRE(std::holds_alternative<Commands::ComputeCalibrationMetrics>(nextCommand()));
    auto metrics = std::make_shared<dai::CalibrationMetrics>();
    metrics->dataConfidence = passes ? 1.0f : 0.0f;
    metrics->calibrationConfidence = 1.0f;
    Access::sendMetrics(consumer, metrics);
    if(passes) {
        REQUIRE(std::holds_alternative<Commands::ApplyCalibration>(nextCommand()));
    }
    REQUIRE(std::holds_alternative<Commands::ResetData>(nextCommand()));
}

TEST_CASE("AutoCalibration replaces the calibration only when the new one is clearly better", "[AutoCalibration]") {
    using Commands = dai::DynamicCalibrationControl::Commands;
    const auto left = dai::CameraBoardSocket::CAM_B, right = dai::CameraBoardSocket::CAM_C;

    ConsumerFixture<UpdateConsumer> fixture;
    auto& consumer = *fixture.consumer;
    consumer.initialConfig->mode = dai::AutoCalibrationConfig::CONTINUOUS;
    consumer.initialConfig->maxIterations = 2;
    dai::EepromData eeprom;
    eeprom.boardName = "current";
    consumer.calibration = dai::CalibrationHandler(eeprom);
    consumer.calibration.setCameraIntrinsics(left, {{800.f, 0.f, 640.f}, {0.f, 800.f, 400.f}, {0.f, 0.f, 1.f}}, 1280, 800);
    auto results = consumer.output.createOutputQueue();
    auto commands = Access::connect(consumer);
    const auto nextCommand = [&] {
        bool timedOut = false;
        auto command = commands->get<dai::DynamicCalibrationControl>(5s, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(command != nullptr);
        return command->command;
    };
    const auto score = [&](const std::string& expected, double calibrationConfidence) {
        const auto command = nextCommand();
        REQUIRE(std::holds_alternative<Commands::ComputeCalibrationMetrics>(command));
        REQUIRE(std::get<Commands::ComputeCalibrationMetrics>(command).calibration.getEepromData().boardName == expected);
        auto metrics = std::make_shared<dai::CalibrationMetrics>();
        metrics->dataConfidence = 1.0;
        metrics->calibrationConfidence = calibrationConfidence;
        Access::sendMetrics(consumer, metrics);
    };
    const auto loadValidationData = [&] {
        REQUIRE(std::holds_alternative<Commands::ResetData>(nextCommand()));
        for(int i = 0; i < consumer.initialConfig->validationSetSize; ++i) {
            REQUIRE(std::holds_alternative<Commands::LoadImage>(nextCommand()));
            Access::sendCoverage(consumer, std::make_shared<dai::CoverageData>());
        }
    };
    const auto recalibrate = [&](std::vector<float> rotationDifference) {
        const auto command = nextCommand();
        REQUIRE(std::holds_alternative<Commands::StartCalibration>(command));
        REQUIRE(std::get<Commands::StartCalibration>(command).limitYawChange);
        Access::sendCoverage(consumer, std::make_shared<dai::CoverageData>());
        eeprom.boardName = "new";
        dai::DynamicCalibrationResult::Data data;
        data.newCalibration = dai::CalibrationHandler(eeprom);
        data.dataConfidence = 1.0;
        data.calibrationDifference.pairwiseRotationDifference[{left, right}] = std::move(rotationDifference);
        Access::sendResult(consumer, std::make_shared<dai::DynamicCalibrationResult>(data, "Calibration succeeded"));
        REQUIRE(std::holds_alternative<Commands::ResetData>(nextCommand()));
    };
    const auto result = [&] {
        bool timedOut = false;
        auto message = results->get<dai::AutoCalibrationResult>(5s, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(message != nullptr);
        return message;
    };

    SECTION("A negligible change keeps the current calibration") {
        consumer.start();
        loadValidationData();
        score("current", 0.5);
        recalibrate({0.03f, 0.f, 0.03f});  // 0.42 px
        const auto message = result();
        REQUIRE(message->passed);
        REQUIRE(message->calibration.getEepromData().boardName == "current");
        REQUIRE_FALSE(commands->has());
    }

    SECTION("A new calibration that scores high but not above the current one is not applied") {
        consumer.start();
        loadValidationData();
        score("current", 0.89);
        recalibrate({0.f, 0.2f, 0.f});
        loadValidationData();
        score("new", 0.97);
        score("current", 0.94);
        REQUIRE(std::holds_alternative<Commands::StartCalibration>(nextCommand()));
    }

    SECTION("A new calibration that beats the current one is applied") {
        consumer.start();
        loadValidationData();
        score("current", 0.3);
        recalibrate({0.f, 0.2f, 0.f});
        loadValidationData();
        score("new", 0.8);
        score("current", 0.4);
        const auto command = nextCommand();
        REQUIRE(std::holds_alternative<Commands::ApplyCalibration>(command));
        REQUIRE(std::get<Commands::ApplyCalibration>(command).calibration.getEepromData().boardName == "new");
        REQUIRE(result()->passed);
    }

    SECTION("World constraints keep the fixed limit, because the score cannot see the yaw they correct") {
        dai::WorldConstraints constraints;
        constraints.socketDistances.push_back({37, left, 1.0f});
        consumer.setWorldConstraints(constraints);
        consumer.start();
        loadValidationData();
        score("current", 0.89);
        recalibrate({0.f, 0.2f, 0.f});
        loadValidationData();
        score("new", 0.92);
        REQUIRE(std::holds_alternative<Commands::ApplyCalibration>(nextCommand()));
    }
}

// The RVC4 firmware constructs the node from these properties and starts from their config; the construction itself
// needs the firmware build (no subnodes) and is covered by the on-device auto_calibration_test.
TEST_CASE("AutoCalibration on the device serializes its current config in the properties", "[AutoCalibration]") {
    const auto type = GENERATE(dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK);
    CAPTURE(static_cast<int>(type));

    dai::Pipeline pipeline{false};
    auto node = pipeline.create<dai::node::AutoCalibration>();
    // Replace the config after create(), as the Python property and the pipeline's implicit node setup do, and
    // edit it once more through the pointer.
    node->initialConfig = std::make_shared<dai::AutoCalibrationConfig>(dai::AutoCalibrationConfig::CONTINUOUS, 7, 0.8, 0.6, 3, 4, 2, false);
    node->initialConfig->maxIterations = 9;
    node->setRunOnHost(false);

    std::vector<std::uint8_t> data;
    Access::properties(*node).serialize(data, type);
    dai::AutoCalibrationProperties decoded;
    REQUIRE(dai::utility::deserialize(data, decoded, type));

    const auto& config = decoded.initialConfig;
    REQUIRE(config.mode == dai::AutoCalibrationConfig::CONTINUOUS);
    REQUIRE(config.sleepingTime == 7);
    REQUIRE(config.calibrationConfidenceThreshold == Catch::Approx(0.8));
    REQUIRE(config.dataConfidenceThreshold == Catch::Approx(0.6));
    REQUIRE(config.maxIterations == 9);
    REQUIRE(config.maxImagesPerRecalibration == 4);
    REQUIRE(config.validationSetSize == 2);
    REQUIRE_FALSE(config.flashCalibration);
}

TEST_CASE("AutoCalibration runs on the host by default and its DynamicCalibration follows", "[AutoCalibration]") {
    dai::Pipeline pipeline{false};
    auto node = pipeline.create<dai::node::AutoCalibration>();
    REQUIRE(node->runOnHost());
    REQUIRE(Access::dynamicCalibrationRunsOnHost(*node));

    // Without a device the DynamicCalibration subnode checks the platform when the pipeline is built.
    node->setRunOnHost(false);
    REQUIRE_FALSE(node->runOnHost());
    REQUIRE_FALSE(Access::dynamicCalibrationRunsOnHost(*node));

    node->setRunOnHost(true);
    REQUIRE(node->runOnHost());
    REQUIRE(Access::dynamicCalibrationRunsOnHost(*node));
}

TEST_CASE("AutoCalibration hands its thread policy to the DynamicCalibration properties", "[AutoCalibration][ThreadPolicy]") {
    const auto type = GENERATE(dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK);
    CAPTURE(static_cast<int>(type));

    dai::Pipeline pipeline{false};
    auto node = pipeline.create<dai::node::AutoCalibration>();
    // Empty by default, so the firmware defaults (DCL_* environment) stay in effect.
    const auto unset = node->getThreadPolicy();
    REQUIRE_FALSE(unset.schedulerThreads.has_value());
    REQUIRE_FALSE(unset.openCvThreads.has_value());
    REQUIRE_FALSE(unset.niceness.has_value());
    REQUIRE_FALSE(unset.cpuAffinity.has_value());

    dai::DynamicCalibrationThreadPolicy policy;
    policy.schedulerThreads = 2;
    policy.openCvThreads = 3;
    policy.niceness = 5;
    policy.cpuAffinity = std::vector<std::uint32_t>{0, 1, 2};
    node->setThreadPolicy(policy);

    // The DynamicCalibration subnode runs the library, so the policy has to reach its properties on the wire.
    std::vector<std::uint8_t> data;
    Access::dynamicCalibrationProperties(*node).serialize(data, type);
    dai::DynamicCalibrationProperties decoded;
    REQUIRE(dai::utility::deserialize(data, decoded, type));

    const auto& restored = decoded.threadPolicy;
    REQUIRE(restored.schedulerThreads == 2);
    REQUIRE(restored.openCvThreads == 3);
    REQUIRE(restored.niceness == 5);
    REQUIRE(restored.cpuAffinity == std::vector<std::uint32_t>{0, 1, 2});
    REQUIRE(node->getThreadPolicy().cpuAffinity == restored.cpuAffinity);
}
