#include <spdlog/common.h>

#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/log/LogCallback.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/pipeline/InputQueue.hpp"

// Run explicitly on a 63D board with updated firmware: logging_test '[.dangerous]'.
TEST_CASE("63D IR shared power budget can be bypassed explicitly", "[.dangerous]") {
    const bool dangerous = GENERATE(false, true);
    std::mutex logMutex;
    std::condition_variable logCv;
    bool capped = false;
    bool matchedCurrent = false;
    dai::Device::Config config;
    config.logLevel = dai::LogLevel::WARN;
    config.board.logDevicePrints = true;
    dai::DeviceInfo deviceInfo;
    {
        dai::Device probe(config);
        if(probe.getPlatform() != dai::Platform::RVC2) {
            SKIP("Requires an RVC2 device");
        }
        const auto properties = probe.getProperties();
        if(!properties.calibData.has_value()) {
            SKIP("Requires board calibration data to identify supported hardware");
        }
        const auto& eeprom = properties.calibData.value();
        const bool limitedBoard = (eeprom.boardName == "EL2086" && eeprom.boardRev == "R6M5E6" && eeprom.boardConf == "IR-C59M00-00")
                                  || (eeprom.boardName == "EL2086-ASM" && eeprom.boardConf == "IR-C59M07-00");
        if(!limitedBoard) {
            SKIP("Requires a 63D board with the shared IR power budget");
        }
        deviceInfo.deviceId = probe.getDeviceId();
    }
    config.dangerousIrPowerOverride = dangerous;
    dai::Device device(config, deviceInfo);

    // Calibration reads redo board lookups and must not cancel the explicit override.
    device.readCalibrationOrDefault();
    device.readFactoryCalibrationOrDefault();

    const int callbackId = device.addLogCallback([&](dai::LogMessage message) {
        std::lock_guard<std::mutex> lock(logMutex);
        if(message.payload.find("combined power budget") != std::string::npos) capped = true;
        if(message.payload.find(dangerous ? "flood: 450.00 mA" : "flood: 337.50 mA") != std::string::npos) matchedCurrent = true;
        logCv.notify_all();
    });

    // Cross the normal 45% shared budget without requesting maximum emitter power.
    REQUIRE(device.setIrLaserDotProjectorIntensity(0.3f));
    REQUIRE(device.setIrFloodLightIntensity(0.3f));
    REQUIRE(device.setIrLaserDotProjectorIntensity(0.0f));
    REQUIRE(device.setIrFloodLightIntensity(0.0f));
    {
        std::unique_lock<std::mutex> lock(logMutex);
        REQUIRE(logCv.wait_for(lock, std::chrono::seconds(2), [&]() { return matchedCurrent && (dangerous || capped); }));
    }
    REQUIRE(device.removeLogCallback(callbackId));
    REQUIRE(capped == !dangerous);
}

class LoggingTestFixture {
   public:
    // Book-keeping
    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::Script> script;
    std::shared_ptr<dai::InputQueue> in;
    std::shared_ptr<dai::MessageQueue> out;
    std::array<bool, static_cast<int>(dai::LogLevel::OFF)> arrivedLogs;
    std::shared_ptr<dai::Device> device;

    LoggingTestFixture() {
        device = pipeline.getDefaultDevice();
    }

    void setupPipeline() {
        script = pipeline.create<dai::node::Script>();
        script->setScript(R"(
            while True:
                _ = node.io["log"].get()
                node.trace("TRACE")
                node.debug("DEBUG")
                node.info("INFO")
                node.warn("WARN")
                node.error("ERROR")
                node.critical("CRITICAL")

                message = Buffer(10)
                node.io["out"].send(message)
            )");

        in = script->inputs["log"].createInputQueue();
        out = script->outputs["out"].createOutputQueue();
    }

    void verifyLogs(dai::LogLevel logLevel) {
        std::string expectedNodeIdName = "Script(" + std::to_string(script->id) + ")";
        arrivedLogs.fill(false);

        auto logLevelConverted = static_cast<typename std::underlying_type<dai::LogLevel>::type>(logLevel);
        auto callbackSink = [this, logLevelConverted, &expectedNodeIdName](dai::LogMessage message) {
            // Accept logs only from our Script node
            if(message.nodeIdName != expectedNodeIdName) return;

            auto messageLevelConverted = static_cast<typename std::underlying_type<dai::LogLevel>::type>(message.level);
            REQUIRE(messageLevelConverted >= logLevelConverted);
            if(messageLevelConverted < arrivedLogs.size()) {
                arrivedLogs[messageLevelConverted] = true;
            } else {
                FAIL();
            }
        };

        // Add callback function
        int callbackId = pipeline.getDefaultDevice()->addLogCallback(callbackSink);

        in->send(std::make_shared<dai::Buffer>());
        out->get();

        using namespace std::chrono;
        std::this_thread::sleep_for(milliseconds(200));

        // Remove callback function
        pipeline.getDefaultDevice()->removeLogCallback(callbackId);

        for(int i = 0; i < arrivedLogs.size(); i++) {
            if(i < logLevelConverted) REQUIRE(!arrivedLogs[i]);
            if(i >= logLevelConverted) REQUIRE(arrivedLogs[i]);
        }
    }

    void restoreLogLevels() {
        device->setLogLevel(dai::LogLevel::WARN);
        device->setLogOutputLevel(dai::LogLevel::WARN);
    }
};

void testDeviceLogLevel(dai::LogLevel logLevel) {
    LoggingTestFixture fixture;
    fixture.setupPipeline();

    // Set log level before start
    fixture.device->setLogLevel(logLevel);
    fixture.device->setLogOutputLevel(logLevel);

    // Make sure the log level was set correctly
    REQUIRE(fixture.device->getLogLevel() == logLevel);
    REQUIRE(fixture.script->getLogLevel() == logLevel);
    REQUIRE(fixture.device->getNodeLogLevel(fixture.script->id) == logLevel);

    // Start pipeline
    fixture.pipeline.start();

    // The log level should be set correctly after start
    REQUIRE(fixture.device->getLogLevel() == logLevel);
    REQUIRE(fixture.script->getLogLevel() == logLevel);
    REQUIRE(fixture.device->getNodeLogLevel(fixture.script->id) == logLevel);

    // Verify longs
    fixture.verifyLogs(logLevel);

    // Restore default log levels
    fixture.restoreLogLevels();
}

void testNodeLogLevel(dai::LogLevel logLevel, bool beforeStart) {
    // Setup pipeline
    LoggingTestFixture fixture;
    fixture.setupPipeline();
    if(beforeStart) {
        fixture.pipeline.start();
    }

    // Set log level to CRITICAL for the whole device
    fixture.device->setLogLevel(dai::LogLevel::CRITICAL);
    REQUIRE(fixture.device->getLogLevel() == dai::LogLevel::CRITICAL);
    REQUIRE(fixture.script->getLogLevel() == dai::LogLevel::CRITICAL);

    // Set log level before start
    fixture.script->setLogLevel(logLevel);
    fixture.device->setLogOutputLevel(logLevel);

    // Make sure the log level was set correctly
    REQUIRE(fixture.script->getLogLevel() == logLevel);
    REQUIRE(fixture.device->getNodeLogLevel(fixture.script->id) == logLevel);
    REQUIRE(fixture.device->getLogLevel() == dai::LogLevel::CRITICAL);

    if(!beforeStart) {
        fixture.pipeline.start();
    }

    // The log level should be set correctly after start
    REQUIRE(fixture.script->getLogLevel() == logLevel);
    REQUIRE(fixture.device->getNodeLogLevel(fixture.script->id) == logLevel);
    REQUIRE(fixture.device->getLogLevel() == dai::LogLevel::CRITICAL);

    // Verify logs
    fixture.verifyLogs(logLevel);

    // Verify that we can set the log level dynamically = when the pipeline is running
    fixture.script->setLogLevel(dai::LogLevel::WARN);
    fixture.device->setLogOutputLevel(dai::LogLevel::WARN);
    fixture.verifyLogs(dai::LogLevel::WARN);

    // Setting log back to ERROR should affect all nodes
    fixture.device->setLogLevel(dai::LogLevel::ERR);
    REQUIRE(fixture.device->getLogLevel() == dai::LogLevel::ERR);
    REQUIRE(fixture.script->getLogLevel() == dai::LogLevel::ERR);
    REQUIRE(fixture.device->getNodeLogLevel(fixture.script->id) == dai::LogLevel::ERR);

    // Restore default log levels
    fixture.restoreLogLevels();
}

/**********************************************************************************************************/
/**********************************************************************************************************/
/**********************************************************************************************************/
TEST_CASE("Device TRACE") {
    testDeviceLogLevel(dai::LogLevel::TRACE);
}

TEST_CASE("Device DEBUG") {
    testDeviceLogLevel(dai::LogLevel::DEBUG);
}

TEST_CASE("Device INFO") {
    testDeviceLogLevel(dai::LogLevel::INFO);
}

TEST_CASE("Device WARN") {
    testDeviceLogLevel(dai::LogLevel::WARN);
}

TEST_CASE("Device ERR") {
    testDeviceLogLevel(dai::LogLevel::ERR);
}

TEST_CASE("Device CRITICAL") {
    testDeviceLogLevel(dai::LogLevel::CRITICAL);
}

TEST_CASE("Device OFF") {
    testDeviceLogLevel(dai::LogLevel::OFF);
}

/**********************************************************************************************************/
/**********************************************************************************************************/
/**********************************************************************************************************/
TEST_CASE("Node TRACE") {
    testNodeLogLevel(dai::LogLevel::TRACE, true);
}

TEST_CASE("Node DEBUG") {
    testNodeLogLevel(dai::LogLevel::DEBUG, false);
}

TEST_CASE("Node INFO") {
    testNodeLogLevel(dai::LogLevel::INFO, true);
}

TEST_CASE("Node WARN") {
    testNodeLogLevel(dai::LogLevel::WARN, false);
}

TEST_CASE("Node ERR") {
    testNodeLogLevel(dai::LogLevel::ERR, false);
}

TEST_CASE("Node CRITICAL") {
    testNodeLogLevel(dai::LogLevel::CRITICAL, true);
}

TEST_CASE("Node OFF") {
    testNodeLogLevel(dai::LogLevel::OFF, true);
}

TEST_CASE("Device log messages reach the host log callback as they reach the device log callback") {
    LoggingTestFixture fixture;
    fixture.setupPipeline();
    fixture.device->setLogLevel(dai::LogLevel::TRACE);
    fixture.device->setLogOutputLevel(dai::LogLevel::TRACE);
    const std::string scriptName = "Script(" + std::to_string(fixture.script->id) + ")";

    std::mutex mtx;
    std::vector<dai::LogMessage> fromDevice;
    std::vector<dai::LogMessage> fromHost;
    auto collect = [&](std::vector<dai::LogMessage>& into) {
        return [&, scriptName](dai::LogMessage msg) {
            if(msg.nodeIdName != scriptName) return;
            std::lock_guard<std::mutex> l(mtx);
            into.push_back(std::move(msg));
        };
    };
    const int deviceCallbackId = fixture.device->addLogCallback(collect(fromDevice));
    const int hostCallbackId = dai::addLogCallback(collect(fromHost));

    std::atomic<bool> stop{false};
    std::atomic<bool> calledAfterRemove{false};
    std::atomic<bool> removeFailed{false};
    std::atomic<int> churnCalls{0};
    std::thread churn([&]() {
        while(!stop) {
            auto removed = std::make_shared<std::atomic<bool>>(false);
            const int id = dai::addLogCallback([&, removed](dai::LogMessage) {
                churnCalls++;
                if(*removed) calledAfterRemove = true;
            });
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            if(!dai::removeLogCallback(id)) removeFailed = true;
            *removed = true;
        }
    });
    struct OnExit {
        std::function<void()> run;
        ~OnExit() {
            run();
        }
    } cleanup{[&]() {
        stop = true;
        if(churn.joinable()) churn.join();
        fixture.device->removeLogCallback(deviceCallbackId);
        dai::removeLogCallback(hostCallbackId);
    }};

    fixture.pipeline.start();
    constexpr size_t rounds = 200;
    constexpr size_t messagesPerRound = 6;
    for(size_t i = 0; i < rounds; i++) {
        fixture.in->send(std::make_shared<dai::Buffer>());
        fixture.out->get();
    }
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < deadline) {
        {
            std::lock_guard<std::mutex> l(mtx);
            if(fromDevice.size() >= rounds * messagesPerRound && fromHost.size() == fromDevice.size()) break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    stop = true;
    churn.join();
    REQUIRE(fixture.device->removeLogCallback(deviceCallbackId));
    REQUIRE(dai::removeLogCallback(hostCallbackId));
    fixture.restoreLogLevels();

    REQUIRE_FALSE(removeFailed);
    REQUIRE_FALSE(calledAfterRemove);
    REQUIRE(churnCalls > 0);
    REQUIRE(fromDevice.size() >= rounds * messagesPerRound);
    REQUIRE(fromHost.size() == fromDevice.size());
    for(size_t i = 0; i < fromHost.size(); i++) {
        const auto& host = fromHost[i];
        const auto& device = fromDevice[i];
        REQUIRE(host.payload == device.payload);
        REQUIRE(host.level == device.level);
        REQUIRE(host.colorRangeStart == device.colorRangeStart);
        REQUIRE(host.colorRangeEnd == device.colorRangeEnd);
        const auto hostTime = std::chrono::seconds(host.time.sec) + std::chrono::nanoseconds(host.time.nsec);
        const auto deviceTime = std::chrono::seconds(device.time.sec) + std::chrono::nanoseconds(device.time.nsec);
        REQUIRE(hostTime == std::chrono::duration_cast<spdlog::log_clock::duration>(deviceTime));
    }
}
