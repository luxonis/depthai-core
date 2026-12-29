#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <thread>
#include <variant>
#include <vector>

#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/CameraControl.hpp"
#include "depthai/pipeline/datatype/DynamicCalibrationControl.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "depthai/utility/Serialization.hpp"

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

TEST_CASE("Pipeline::processTasks returns after the chrono timeout", "[time_overloads]") {
    dai::Pipeline pipeline(false);
    const auto start = std::chrono::steady_clock::now();
    pipeline.processTasks(true, 20ms);
    pipeline.processTasks(false, 0ms);
    pipeline.processTasks();
    REQUIRE(std::chrono::steady_clock::now() - start < 10s);
}

TEST_CASE("LockingQueue - callbacks can use the queue", "[LockingQueue][callback]") {
    dai::LockingQueue<int> queue(2, true);

    size_t sizeAfterPush = 0;
    REQUIRE(queue.push(1, [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::SUCCESS) sizeAfterPush = queue.getSize();
    }));
    REQUIRE(sizeAfterPush == 1);
    REQUIRE(queue.push(2));

    bool fullWhenCancelled = false;
    REQUIRE_FALSE(queue.tryWaitAndPush(3, std::chrono::milliseconds(10), [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::CANCELLED) fullWhenCancelled = queue.isFull();
    }));
    REQUIRE(fullWhenCancelled);

    std::vector<int> values;
    std::vector<unsigned> sizes;
    REQUIRE(queue.consumeAll([&](int& value) {
        values.push_back(value);
        sizes.push_back(queue.getSize());
    }));
    REQUIRE(values == std::vector<int>{1, 2});
    REQUIRE(sizes == std::vector<unsigned>{0, 0});
}

TEST_CASE("LockingQueue - a waiting reader gets the item while the push callback runs", "[LockingQueue][callback]") {
    dai::LockingQueue<int> queue(2, true);
    std::promise<int> popped;
    auto poppedValue = popped.get_future();
    std::thread reader([&]() {
        int value = 0;
        if(queue.waitAndPop(value)) popped.set_value(value);
    });

    bool readerGotItemDuringCallback = false;
    REQUIRE(queue.push(7, [&](dai::LockingQueueState state, size_t) {
        if(state == dai::LockingQueueState::SUCCESS) readerGotItemDuringCallback = poppedValue.wait_for(std::chrono::seconds(5)) == std::future_status::ready;
    }));
    reader.join();

    REQUIRE(readerGotItemDuringCallback);
    REQUIRE(poppedValue.get() == 7);
}
