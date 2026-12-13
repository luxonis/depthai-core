#include <atomic>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <stdexcept>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/node/SystemLogger.hpp"

void testSystemLoggerNode(const dai::SystemInformation& info) {
    // DDR memory
    REQUIRE(info.ddrMemoryUsage.used > 0);
    REQUIRE(info.ddrMemoryUsage.used < info.ddrMemoryUsage.total);
    REQUIRE(info.ddrMemoryUsage.remaining < info.ddrMemoryUsage.total);

    // CMX Process memory
    REQUIRE(info.cmxMemoryUsage.used > 0);
    REQUIRE(info.cmxMemoryUsage.used < info.cmxMemoryUsage.total);
    REQUIRE(info.cmxMemoryUsage.remaining < info.cmxMemoryUsage.total);

    // LeonCSS heap usage
    REQUIRE(info.leonCssMemoryUsage.used > 0);
    REQUIRE(info.leonCssMemoryUsage.used < info.leonCssMemoryUsage.total);
    REQUIRE(info.leonCssMemoryUsage.remaining < info.leonCssMemoryUsage.total);

    // LeonMSS heap usage
    REQUIRE(info.leonMssMemoryUsage.used > 0);
    REQUIRE(info.leonMssMemoryUsage.used < info.leonMssMemoryUsage.total);
    REQUIRE(info.leonMssMemoryUsage.remaining < info.leonMssMemoryUsage.total);

    // Average CPU Usage
    REQUIRE(info.leonCssCpuUsage.average > 0.0f);
    REQUIRE(info.leonCssCpuUsage.average < 1.0f);
    REQUIRE(info.leonMssCpuUsage.average > 0.0f);
    REQUIRE(info.leonMssCpuUsage.average < 1.0f);

    // Temperatures (-40.96°C indicates non working sensor)
    REQUIRE(info.chipTemperature.css > -40.0f);
    REQUIRE(info.chipTemperature.mss > -40.0f);
    REQUIRE(info.chipTemperature.upa > -40.0f);
    REQUIRE(info.chipTemperature.dss > -40.0f);

    float total = info.chipTemperature.css + info.chipTemperature.mss + info.chipTemperature.upa + info.chipTemperature.dss;
    REQUIRE(info.chipTemperature.average == Catch::Approx(total / 4.0f).epsilon(0.01));
}

void testSystemLoggerNode(const dai::SystemInformationRVC4& info, dai::Platform platform) {
    // DDR memory
    REQUIRE(info.ddrMemoryUsage.used > 0);
    REQUIRE(info.ddrMemoryUsage.used < info.ddrMemoryUsage.total);
    REQUIRE(info.ddrMemoryUsage.remaining < info.ddrMemoryUsage.total);

    // Device Process
    REQUIRE(info.processMemoryUsage > 0);
    REQUIRE(info.processMemoryUsage < info.ddrMemoryUsage.used / 1024);
    REQUIRE(info.processMemoryUsage < info.ddrMemoryUsage.total / 1024);
    if(platform == dai::Platform::RVC2NG) {
        REQUIRE(info.ddrMemoryUsage.used + info.ddrMemoryUsage.remaining == info.ddrMemoryUsage.total);
        auto checkUsage = [](const dai::CpuUsage& usage) {
            REQUIRE(usage.average >= 0.0f);
            REQUIRE(usage.average <= 1.0f);
            REQUIRE(usage.msTime == Catch::Approx(200).margin(80));
        };
        checkUsage(info.cpuAvgUsage);
        checkUsage(info.processCpuAvgUsage);
        REQUIRE_FALSE(info.cpuUsages.empty());
        for(const auto& cpu : info.cpuUsages) checkUsage(cpu);
        const auto& t = info.chipTemperature;
        for(float value : {t.cpuss, t.gpuss, t.mdmss, t.video, t.ddr, t.camera}) REQUIRE(std::isnan(value));
        REQUIRE(t.average > -40);
        REQUIRE(t.average < 150);
        return;
    }
    REQUIRE(info.processCpuAvgUsage.average > 0.0f);
    REQUIRE(info.processCpuAvgUsage.average < 1.0f);

    // Average CPU Usage
    REQUIRE(info.cpuAvgUsage.average > 0.0f);
    REQUIRE(info.cpuAvgUsage.average < 1.0f);

    // Temperatures (-40.96°C indicates non working sensor)
    REQUIRE(info.chipTemperature.cpuss > -40.0f);
    REQUIRE(info.chipTemperature.gpuss > -40.0f);
    REQUIRE(info.chipTemperature.mdmss > -40.0f);
    REQUIRE(info.chipTemperature.video > -40.0f);
    REQUIRE(info.chipTemperature.ddr > -40.0f);
    REQUIRE(info.chipTemperature.camera > -40.0f);

    float total = info.chipTemperature.cpuss + info.chipTemperature.gpuss + info.chipTemperature.mdmss + info.chipTemperature.video + info.chipTemperature.ddr
                  + info.chipTemperature.camera;
    REQUIRE(info.chipTemperature.average == Catch::Approx(total / 6.0f).epsilon(0.01));
}

TEST_CASE("Test SystemLogger Node") {
    dai::Pipeline p;
    auto logger = p.create<dai::node::SystemLogger>();
    auto loggerQueue = logger->out.createOutputQueue(4, false);
    auto device = p.getDefaultDevice();
    auto platform = device->getPlatform();
    auto reports = std::make_shared<std::atomic<int>>(0);
    int callbackId = 0;
    if(platform == dai::Platform::RVC2NG) {
        logger->setRate(5);
        device->setLogLevel(dai::LogLevel::INFO);
        callbackId = device->addLogCallback([reports](const dai::LogMessage& message) {
            if(message.level == dai::LogLevel::INFO && message.payload.find("Temperatures - Average:") != std::string::npos) ++*reports;
        });
        device->setSystemInformationLoggingRate(3);
        REQUIRE_THROWS_AS(device->setSystemInformationLoggingRate(1001), std::runtime_error);
        REQUIRE(device->getSystemInformationLoggingRate() == 3);
    }

    p.start();
    for(int i = 0; i < 10; i++) {
        if(platform == dai::Platform::RVC2) {
            auto sysInfo = loggerQueue->get<dai::SystemInformation>();
            REQUIRE(sysInfo != nullptr);
            testSystemLoggerNode(*sysInfo);
        } else {
            bool timedOut = false;
            auto sysInfo = loggerQueue->get<dai::SystemInformationRVC4>(std::chrono::seconds(3), timedOut);
            REQUIRE_FALSE(timedOut);
            REQUIRE(sysInfo != nullptr);
            testSystemLoggerNode(*sysInfo, platform);
            if(i == 0 && (platform == dai::Platform::RVC2NG || platform == dai::Platform::RVC4)) {
                const auto memory = device->getDdrMemoryUsage();
                REQUIRE(memory.total == sysInfo->ddrMemoryUsage.total);
                REQUIRE(memory.used + memory.remaining == memory.total);
                const auto rss = device->getProcessMemoryUsage();
                REQUIRE(rss > 0);
                REQUIRE(rss < memory.total / 1024);
            }
            if(i == 0 && platform == dai::Platform::RVC2NG) {
                const auto t = device->getChipTemperature();
                for(float value : {t.css, t.mss, t.upa, t.dss}) REQUIRE(std::isnan(value));
                REQUIRE(t.average == Catch::Approx(sysInfo->chipTemperature.average).margin(5));
            }
        }
    }
    if(platform == dai::Platform::RVC2NG) {
        device->setSystemInformationLoggingRate(0);
        REQUIRE(device->getSystemInformationLoggingRate() == 0);
        REQUIRE(device->removeLogCallback(callbackId));
        REQUIRE(reports->load() >= 2);
    }
}
