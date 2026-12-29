#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <thread>
#include <variant>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/CameraControl.hpp"
#include "depthai/pipeline/datatype/DynamicCalibrationControl.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "depthai/utility/Serialization.hpp"
#include "depthai/xlink/XLinkConnection.hpp"

using namespace std::chrono_literals;

namespace {

using DCC = dai::DynamicCalibrationControl;
using StartCalibration = DCC::Commands::StartCalibration;

StartCalibration startCalibrationFromFloats(float loadImagePeriod, float calibrationPeriod, bool keepCameraCenters) {
    StartCalibration command;
    command.loadImagePeriod = loadImagePeriod;
    command.calibrationPeriod = calibrationPeriod;
    command.keepCameraCenters = keepCameraCenters;
    return command;
}

void requireSameWireFormat(const StartCalibration& actual, const StartCalibration& expected) {
    DCC actualMessage(actual);
    DCC expectedMessage = actualMessage;
    expectedMessage.command = expected;
    for(auto type : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK}) {
        const auto actualBytes = dai::utility::serialize(actualMessage, type);
        REQUIRE_FALSE(actualBytes.empty());
        REQUIRE(actualBytes == dai::utility::serialize(expectedMessage, type));
    }
}

StartCalibration startCommand(const std::shared_ptr<DCC>& message) {
    REQUIRE(std::holds_alternative<StartCalibration>(message->command));
    return std::get<StartCalibration>(message->command);
}

struct TaskWait {
    std::chrono::milliseconds elapsed;
    bool taskRan;
};

// Calls processTasks(...) on a host-only pipeline that gets its first task after one second.
template <typename Call>
TaskWait processTasksWithLateTask(Call call) {
    std::atomic<bool> taskRan{false};
    dai::Pipeline pipeline(false);
    std::thread poster([&] {
        std::this_thread::sleep_for(1s);
        pipeline.addTask([&] { taskRan = true; });
    });
    const auto start = std::chrono::steady_clock::now();
    call(pipeline);
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start);
    const bool ran = taskRan.load();
    poster.join();
    return {elapsed, ran};
}

}  // namespace

TEST_CASE("MessageGroup::isSynced takes a chrono threshold", "[time_overloads]") {
    auto makeBuffer = [](std::chrono::milliseconds device) {
        auto buffer = std::make_shared<dai::Buffer>();
        buffer->setTimestampDevice(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration>(device));
        return buffer;
    };

    dai::MessageGroup group;
    group.add("a", makeBuffer(1000ms));
    group.add("b", makeBuffer(1020ms));

    REQUIRE(group.isSynced(20ms));
    REQUIRE(group.isSynced(std::chrono::nanoseconds(20'000'000)));
    REQUIRE_FALSE(group.isSynced(19ms));
    REQUIRE_FALSE(group.isSynced(std::chrono::nanoseconds(19'999'999)));
}

TEST_CASE("StartCalibration chrono constructor keeps the float wire format", "[time_overloads]") {
    SECTION("default periods") {
        const StartCalibration command;
        REQUIRE(command.loadImagePeriod == 0.5f);
        REQUIRE(command.calibrationPeriod == 5.0f);
        REQUIRE(command.keepCameraCenters);
        requireSameWireFormat(command, startCalibrationFromFloats(0.5f, 5.0f, true));
    }

    SECTION("explicit periods") {
        const StartCalibration command(250ms, 7500ms, false);
        REQUIRE(command.loadImagePeriod == 0.25f);
        REQUIRE(command.calibrationPeriod == 7.5f);
        REQUIRE_FALSE(command.keepCameraCenters);
        requireSameWireFormat(command, startCalibrationFromFloats(0.25f, 7.5f, false));
    }

    SECTION("default calibration period") {
        const StartCalibration command(2s);
        REQUIRE(command.loadImagePeriod == 2.0f);
        REQUIRE(command.calibrationPeriod == 5.0f);
        requireSameWireFormat(command, startCalibrationFromFloats(2.0f, 5.0f, true));
    }
}

TEST_CASE("DynamicCalibrationControl::startCalibration chrono overload", "[time_overloads]") {
    SECTION("no arguments") {
        const auto command = startCommand(DCC::startCalibration());
        requireSameWireFormat(command, startCalibrationFromFloats(0.5f, 5.0f, true));
    }

    SECTION("chrono periods") {
        const auto command = startCommand(DCC::startCalibration(100ms, 3s, false));
        REQUIRE(command.loadImagePeriod == Catch::Approx(0.1f));
        REQUIRE(command.calibrationPeriod == 3.0f);
        REQUIRE_FALSE(command.keepCameraCenters);
        requireSameWireFormat(command, startCalibrationFromFloats(0.1f, 3.0f, false));
    }

    SECTION("fractional seconds") {
        const auto command = startCommand(DCC::startCalibration(std::chrono::duration<float>(0.75f)));
        REQUIRE(command.loadImagePeriod == 0.75f);
        REQUIRE(command.calibrationPeriod == 5.0f);
        REQUIRE(command.keepCameraCenters);
    }
}

TEST_CASE("CameraControl chrono overloads store microseconds", "[time_overloads]") {
    SECTION("setManualExposure") {
        dai::CameraControl control;
        control.setManualExposure(10ms, 400);
        REQUIRE(control.expManual.exposureTimeUs == 10000);
        REQUIRE(control.expManual.sensitivityIso == 400);
        REQUIRE(control.getExposureTime() == 10ms);

        dai::CameraControl microsecondControl;
        microsecondControl.setManualExposure(std::chrono::microseconds(12345), 800);
        REQUIRE(microsecondControl.expManual.exposureTimeUs == 12345);
    }

    SECTION("setAutoExposureLimit") {
        dai::CameraControl control;
        control.setAutoExposureLimit(33ms);
        REQUIRE(control.aeMaxExposureTimeUs == 33000);

        dai::CameraControl microsecondControl;
        microsecondControl.setAutoExposureLimit(std::chrono::microseconds(16667));
        REQUIRE(microsecondControl.aeMaxExposureTimeUs == 16667);
    }
}

TEST_CASE("Pipeline::processTasks waits without a time limit only without a timeout or with a negative number", "[time_overloads]"){
    SECTION("no timeout: waits for the task"){const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(true); });
REQUIRE(result.taskRan);
REQUIRE(result.elapsed >= 900ms);
}
SECTION("chrono timeout longer than the wait: returns after the task") {
    const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(true, 10s); });
    REQUIRE(result.taskRan);
    REQUIRE(result.elapsed < 9s);
}
SECTION("chrono timeout shorter than the wait: returns at the timeout") {
    const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(true, 100ms); });
    REQUIRE_FALSE(result.taskRan);
    REQUIRE(result.elapsed >= 100ms);
    REQUIRE(result.elapsed < 900ms);
}
SECTION("chrono timeout of zero or less: does not wait") {
    for(const auto timeout : {0ms, -5ms}) {
        const auto result = processTasksWithLateTask([timeout](dai::Pipeline& p) { p.processTasks(true, timeout); });
        REQUIRE_FALSE(result.taskRan);
        REQUIRE(result.elapsed < 500ms);
    }
}
SECTION("waitForTasks false: does not wait, also with a timeout") {
    const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(false, 10s); });
    REQUIRE_FALSE(result.taskRan);
    REQUIRE(result.elapsed < 500ms);
}
DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
SECTION("old number -1.0 or NaN: waits for the task") {
    for(const double timeoutSeconds : {-1.0, std::nan("")}) {
        const auto result = processTasksWithLateTask([timeoutSeconds](dai::Pipeline& p) { p.processTasks(true, timeoutSeconds); });
        REQUIRE(result.taskRan);
        REQUIRE(result.elapsed >= 900ms);
    }
}
SECTION("old number 0: does not wait") {
    const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(true, 0.0); });
    REQUIRE_FALSE(result.taskRan);
    REQUIRE(result.elapsed < 500ms);
}
SECTION("old number 0.1: returns at the timeout") {
    const auto result = processTasksWithLateTask([](dai::Pipeline& p) { p.processTasks(true, 0.1); });
    REQUIRE_FALSE(result.taskRan);
    REQUIRE(result.elapsed >= 100ms);
    REQUIRE(result.elapsed < 900ms);
}
DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
}

TEST_CASE("The deprecated number overloads give the same result as the chrono overloads", "[time_overloads]") {
    DEPTHAI_BEGIN_SUPPRESS_DEPRECATION_WARNING
    SECTION("CameraControl") {
        dai::CameraControl number;
        dai::CameraControl chrono;
        number.setManualExposure(12345, 800);
        chrono.setManualExposure(std::chrono::microseconds(12345), 800);
        REQUIRE(number.expManual.exposureTimeUs == 12345);
        REQUIRE(number.expManual.exposureTimeUs == chrono.expManual.exposureTimeUs);
        REQUIRE(number.expManual.sensitivityIso == chrono.expManual.sensitivityIso);
        REQUIRE(number.expManual.frameDurationUs == chrono.expManual.frameDurationUs);
        number.setAutoExposureLimit(33000);
        chrono.setAutoExposureLimit(33ms);
        REQUIRE(number.aeMaxExposureTimeUs == 33000);
        REQUIRE(number.aeMaxExposureTimeUs == chrono.aeMaxExposureTimeUs);
        REQUIRE(number.cmdMask == chrono.cmdMask);
    }
    SECTION("StartCalibration and startCalibration") {
        requireSameWireFormat(StartCalibration(0.25f, 7.5f, false), StartCalibration(250ms, 7500ms, false));
        requireSameWireFormat(StartCalibration(2.0f), StartCalibration(2s));
        requireSameWireFormat(startCommand(DCC::startCalibration(0.25f, 7.5f, false)), startCommand(DCC::startCalibration(250ms, 7500ms, false)));
    }
    SECTION("MessageGroup::isSynced") {
        dai::MessageGroup group;
        auto a = std::make_shared<dai::Buffer>();
        auto b = std::make_shared<dai::Buffer>();
        a->setTimestampDevice(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration>(1000ms));
        b->setTimestampDevice(std::chrono::time_point<std::chrono::steady_clock, std::chrono::steady_clock::duration>(1020ms));
        group.add("a", a);
        group.add("b", b);
        for(const std::int64_t thresholdNs : {std::int64_t{-1}, std::int64_t{0}, std::int64_t{19'999'999}, std::int64_t{20'000'000}}) {
            CAPTURE(thresholdNs);
            REQUIRE(group.isSynced(thresholdNs) == group.isSynced(std::chrono::nanoseconds(thresholdNs)));
        }
    }
    SECTION("XLinkConnection::getAllConnectedDevices") {
        REQUIRE_NOTHROW(dai::XLinkConnection::getAllConnectedDevices(X_LINK_ANY_STATE, true, 10));
    }
    DEPTHAI_END_SUPPRESS_DEPRECATION_WARNING
}
