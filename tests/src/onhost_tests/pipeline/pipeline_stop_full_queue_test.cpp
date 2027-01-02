#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <thread>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/RecordControl.hpp"
#include "depthai/pipeline/datatype/RecordStatus.hpp"
#include "depthai/pipeline/node/host/Record.hpp"

namespace {

struct TempDir {
    std::filesystem::path path;
    TempDir() {
        path = std::filesystem::temp_directory_path() / ("dai-stop-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code error;
        std::filesystem::remove_all(path, error);
    }
};

std::shared_ptr<dai::ImgFrame> makeFrame(std::int64_t sequence) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(16);
    frame->setHeight(16);
    frame->setType(dai::ImgFrame::Type::NV12);
    frame->setData(std::vector<std::uint8_t>(16 * 16 * 3 / 2, static_cast<std::uint8_t>(sequence + 1)));
    frame->setSequenceNum(sequence);
    frame->setTimestamp(std::chrono::steady_clock::now());
    frame->setTimestampDevice(frame->getTimestamp());
    return frame;
}

bool waitForFile(const std::filesystem::path& path) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < deadline) {
        std::error_code error;
        if(std::filesystem::is_regular_file(path, error)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

std::filesystem::path framePath(const std::filesystem::path& dir, std::int64_t sequence) {
    std::ostringstream name;
    name << "cam_" << std::setw(8) << std::setfill('0') << sequence << ".dai";
    return dir / "rec" / "cam" / name.str();
}

void stopWithin(dai::Pipeline& pipeline) {
    std::atomic<bool> done{false};
    std::exception_ptr error;
    std::thread worker([&] {
        try {
            pipeline.stop();
        } catch(...) {
            error = std::current_exception();
        }
        done = true;
    });
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while(!done.load() && std::chrono::steady_clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    if(!done.load()) std::_Exit(1);
    worker.join();
    if(error) std::rethrow_exception(error);
}

class IdleSink : public dai::node::CustomThreadedNode<IdleSink> {
   public:
    constexpr static const char* NAME = "IdleSink";
    Input input{*this, {"input", "", true, 1, {{{dai::DatatypeEnum::Buffer, true}}}, false}};

    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
};

template <typename T>
void requireClosed(dai::MessageQueue& queue) {
    REQUIRE_THROWS_WITH(queue.tryGet<T>(), "MessageQueue was closed");
}

bool waitForStarted(const dai::node::RecordVideo& record, std::int32_t segment) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < deadline) {
        const auto status = record.getStatus();
        if(status && status->state == dai::RecordStatus::State::STARTED && status->segment == segment) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

void requireStopped(const dai::node::RecordVideo& record, std::int32_t segment) {
    const auto stopped = record.getStatus();
    REQUIRE(stopped.has_value());
    CHECK(stopped->state == dai::RecordStatus::State::STOPPED);
    CHECK(stopped->segment == segment);
}

}  // namespace

TEST_CASE("pipeline stop returns when a blocking RecordVideo status queue is full") {
    TempDir dir;
    dai::Pipeline pipeline(false);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record->setRunOnHost(true);
    record->setFormat(dai::RecordFormat::RAW_FRAMES);
    record->setOutputDirectory(dir.path);
    record->setRecordingName("rec");
    record->setStreamName("cam");
    record->setWaitForTrigger(true);
    record->setPreTriggerFrames(0);
    auto input = record->input.createInputQueue(64, true);
    auto control = record->inputControl.createInputQueue(64, true);
    auto status = record->status.createOutputQueue(16, true);
    pipeline.start();
    REQUIRE(status->getMaxSize() == 16u);

    for(int segment = 0; segment < 8; ++segment) {
        control->send(dai::RecordControl::start(1, std::chrono::milliseconds(-1)));
        REQUIRE(waitForStarted(*record, segment));
        input->send(makeFrame(segment));
        REQUIRE(waitForFile(framePath(dir.path, segment)));
    }
    const auto fullDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < fullDeadline && status->getSize() < 16u) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(status->getSize() == 16u);
    REQUIRE(status->getMaxSize() == 16u);

    const bool queuedRestart = GENERATE(false, true);
    CAPTURE(queuedRestart);
    if(queuedRestart) {
        REQUIRE(status->tryGet<dai::RecordStatus>() != nullptr);
        REQUIRE(status->getSize() == 15u);
        control->send(dai::RecordControl::start());
        REQUIRE(waitForStarted(*record, 8));
        input->send(makeFrame(8));
        const auto openDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while(std::chrono::steady_clock::now() < openDeadline && status->getSize() < 16u) std::this_thread::yield();
        const auto opened = record->getStatus();
        REQUIRE(opened.has_value());
        REQUIRE(opened->state == dai::RecordStatus::State::STARTED);
        REQUIRE(opened->segment == 8);
        REQUIRE(status->getSize() == 16u);
        control->send(dai::RecordControl::stop());
        control->send(dai::RecordControl::start());
    } else {
        control->send(dai::RecordControl::start(1, std::chrono::milliseconds(-1)));
    }
    const auto blockedState = queuedRestart ? dai::RecordStatus::State::STOPPED : dai::RecordStatus::State::STARTED;
    const auto blockDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < blockDeadline) {
        const auto blocked = record->getStatus();
        if(blocked && blocked->state == blockedState && blocked->segment == 8 && status->getSize() == 16u) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto blocked = record->getStatus();
    REQUIRE(blocked.has_value());
    REQUIRE(blocked->state == blockedState);
    REQUIRE(blocked->segment == 8);
    REQUIRE(status->getSize() == 16u);
    if(!queuedRestart) input->send(makeFrame(8));

    stopWithin(pipeline);
    REQUIRE(status->getMaxSize() == 16u);
    requireStopped(*record, 8);
    if(!queuedRestart) CHECK(std::filesystem::is_regular_file(framePath(dir.path, 8)));
    requireClosed<dai::RecordStatus>(*status);
    pipeline.wait();
}

TEST_CASE("RecordVideo status reaches a slow reader of a short blocking queue without a loss") {
    TempDir dir;
    dai::Pipeline pipeline(false);
    auto record = pipeline.create<dai::node::RecordVideo>();
    record->setRunOnHost(true);
    record->setFormat(dai::RecordFormat::RAW_FRAMES);
    record->setOutputDirectory(dir.path);
    record->setRecordingName("rec");
    record->setStreamName("cam");
    record->setWaitForTrigger(true);
    record->setPreTriggerFrames(0);
    auto input = record->input.createInputQueue(64, true);
    auto control = record->inputControl.createInputQueue(64, true);
    auto status = record->status.createOutputQueue(2, true);
    pipeline.start();

    constexpr int segments = 6;
    std::vector<std::int64_t> sequences;
    std::thread reader([&] {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
        while(static_cast<int>(sequences.size()) < 2 * segments && std::chrono::steady_clock::now() < deadline) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            bool timedOut = false;
            auto message = status->get<dai::RecordStatus>(std::chrono::milliseconds(200), timedOut);
            if(message) sequences.push_back(message->getSequenceNum());
        }
    });
    bool written = true;
    for(int segment = 0; segment < segments && written; ++segment) {
        control->send(dai::RecordControl::start(1, std::chrono::milliseconds(-1)));
        written = waitForStarted(*record, segment);
        if(!written) break;
        input->send(makeFrame(segment));
        written = waitForFile(framePath(dir.path, segment));
    }
    reader.join();
    REQUIRE(written);
    std::vector<std::int64_t> expected(2 * segments);
    for(int index = 0; index < 2 * segments; ++index) expected[static_cast<std::size_t>(index)] = index;
    REQUIRE(sequences == expected);
    stopWithin(pipeline);
    pipeline.wait();
}

TEST_CASE("pipeline stop returns in time when the node linked to an input queue takes no message") {
    dai::Pipeline pipeline(false);
    auto sink = pipeline.create<IdleSink>();
    auto queue = sink->input.createInputQueue(8, true);
    pipeline.start();
    for(int n = 0; n < 5; ++n) queue->send(std::make_shared<dai::Buffer>());
    const auto fullDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < fullDeadline && sink->input.getSize() < 1u) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(sink->input.getSize() == 1u);

    const auto start = std::chrono::steady_clock::now();
    stopWithin(pipeline);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    CHECK(elapsed < std::chrono::seconds(3));
    REQUIRE_THROWS_WITH(queue->send(std::make_shared<dai::Buffer>()), "MessageQueue was closed");
    pipeline.wait();
}
