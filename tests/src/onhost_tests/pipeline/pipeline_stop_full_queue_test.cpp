#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <opencv2/videoio.hpp>
#include <sstream>
#include <thread>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"
#include "depthai/pipeline/datatype/RecordControl.hpp"
#include "depthai/pipeline/datatype/RecordStatus.hpp"
#include "depthai/pipeline/node/host/Record.hpp"
#include "depthai/pipeline/node/host/Replay.hpp"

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

bool writeFrames(cv::VideoWriter& writer) {
    if(!writer.isOpened()) return false;
    cv::Mat frame(48, 64, CV_8UC3, cv::Scalar(32, 64, 96));
    for(int index = 0; index < 12; ++index) {
        frame.setTo(cv::Scalar(index * 10, 64, 96));
        writer.write(frame);
    }
    writer.release();
    return true;
}

std::filesystem::path writeTinyVideo(const std::filesystem::path& dir) {
    const auto mp4 = dir / "clip.mp4";
    cv::VideoWriter writer;
    writer.open(mp4.string(), cv::VideoWriter::fourcc('a', 'v', 'c', '1'), 30.0, cv::Size(64, 48));
    if(!writer.isOpened()) writer.open(mp4.string(), cv::VideoWriter::fourcc('m', 'p', '4', 'v'), 30.0, cv::Size(64, 48));
    if(writeFrames(writer)) {
        std::error_code error;
        if(std::filesystem::is_regular_file(mp4, error) && std::filesystem::file_size(mp4, error) > 100) return mp4;
    }
    const auto avi = dir / "clip.avi";
    writer.open(avi.string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 30.0, cv::Size(64, 48));
    if(writeFrames(writer)) {
        std::error_code error;
        if(std::filesystem::is_regular_file(avi, error) && std::filesystem::file_size(avi, error) > 100) return avi;
    }
    const std::string command =
        "ffmpeg -y -loglevel error -f lavfi -i testsrc=size=64x48:rate=30 -frames:v 12 -c:v libx264 -pix_fmt yuv420p \"" + mp4.string() + "\"";
    if(std::system(command.c_str()) == 0) {
        std::error_code error;
        if(std::filesystem::is_regular_file(mp4, error) && std::filesystem::file_size(mp4, error) > 100) return mp4;
    }
    return {};
}

// Never reads its input
class StatusSink : public dai::node::CustomThreadedNode<StatusSink> {
   public:
    constexpr static const char* NAME = "StatusSink";
    Input input{*this, {"input", "", true, 4, {{{dai::DatatypeEnum::RecordStatus, false}}}, false}};

    void run() override {
        while(mainLoop()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
};

// Takes no message while it runs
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

// A frame that reaches the node before its START is an idle frame and is dropped: send the frame after this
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
        control->send(dai::RecordControl::start(1, -1));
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

    control->send(dai::RecordControl::start(1, -1));
    const auto blockDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < blockDeadline) {
        const auto blocked = record->getStatus();
        if(blocked && blocked->state == dai::RecordStatus::State::STARTED && blocked->segment == 8 && status->getSize() == 16u) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto blocked = record->getStatus();
    REQUIRE(blocked.has_value());
    REQUIRE(blocked->state == dai::RecordStatus::State::STARTED);
    REQUIRE(blocked->segment == 8);
    REQUIRE(status->getSize() == 16u);
    input->send(makeFrame(8));  // The node is held in the STARTED send: stop() must still write this frame

    stopWithin(pipeline);
    REQUIRE(status->getMaxSize() == 16u);
    requireStopped(*record, 8);
    CHECK(std::filesystem::is_regular_file(framePath(dir.path, 8)));
    requireClosed<dai::RecordStatus>(*status);
    pipeline.wait();
}

TEST_CASE("pipeline stop returns when a full status queue has a queued stop then start") {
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
        control->send(dai::RecordControl::start(1, -1));
        REQUIRE(waitForStarted(*record, segment));
        input->send(makeFrame(segment));
        REQUIRE(waitForFile(framePath(dir.path, segment)));
    }
    const auto fullDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < fullDeadline && status->getSize() < 16u) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(status->getSize() == 16u);
    REQUIRE(status->tryGet<dai::RecordStatus>() != nullptr);
    REQUIRE(status->getSize() == 15u);

    control->send(dai::RecordControl::start());
    REQUIRE(waitForStarted(*record, 8));
    input->send(makeFrame(8));
    const auto openDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < openDeadline) {
        const auto opened = record->getStatus();
        if(opened && opened->state == dai::RecordStatus::State::STARTED && opened->segment == 8 && status->getSize() == 16u) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto opened = record->getStatus();
    REQUIRE(opened.has_value());
    REQUIRE(opened->state == dai::RecordStatus::State::STARTED);
    REQUIRE(opened->segment == 8);
    REQUIRE(status->getSize() == 16u);

    control->send(dai::RecordControl::stop());
    control->send(dai::RecordControl::start());
    const auto blockDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < blockDeadline) {
        const auto blocked = record->getStatus();
        if(blocked && blocked->state == dai::RecordStatus::State::STOPPED && blocked->segment == 8 && status->getSize() == 16u) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto blocked = record->getStatus();
    REQUIRE(blocked.has_value());
    REQUIRE(blocked->state == dai::RecordStatus::State::STOPPED);
    REQUIRE(blocked->segment == 8);
    REQUIRE(status->getSize() == 16u);
    REQUIRE(status->getMaxSize() == 16u);

    stopWithin(pipeline);
    REQUIRE(status->getMaxSize() == 16u);
    requireStopped(*record, 8);
    requireClosed<dai::RecordStatus>(*status);
    pipeline.wait();
}

TEST_CASE("pipeline stop returns when a blocking ReplayVideo output queue is full") {
    TempDir dir;
    const auto video = writeTinyVideo(dir.path);
    REQUIRE_FALSE(video.empty());

    dai::Pipeline pipeline(false);
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    replay->setRunOnHost(true);
    replay->setReplayVideoFile(video);
    replay->setOutFrameType(dai::ImgFrame::Type::NV12);
    replay->setLoop(true);
    replay->setFps(200.f);
    auto queue = replay->out.createOutputQueue(4, true);
    pipeline.start();
    REQUIRE(queue->getMaxSize() == 4u);
    const auto fillDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while(std::chrono::steady_clock::now() < fillDeadline && queue->getSize() < 4u) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    const auto filled = queue->getSize();
    REQUIRE(filled == 4u);

    stopWithin(pipeline);
    REQUIRE(queue->getMaxSize() == 4u);
    requireClosed<dai::ImgFrame>(*queue);
    pipeline.wait();
}

TEST_CASE("pipeline stop returns when a Node::Input linked to RecordVideo status is full") {
    TempDir dir;
    dai::Pipeline pipeline(false);
    auto record = pipeline.create<dai::node::RecordVideo>();
    auto sink = pipeline.create<StatusSink>();
    record->setRunOnHost(true);
    record->setFormat(dai::RecordFormat::RAW_FRAMES);
    record->setOutputDirectory(dir.path);
    record->setRecordingName("rec");
    record->setStreamName("cam");
    record->setWaitForTrigger(true);
    record->setPreTriggerFrames(0);
    record->status.link(sink->input);
    auto input = record->input.createInputQueue(64, true);
    auto control = record->inputControl.createInputQueue(64, true);
    pipeline.start();
    REQUIRE(sink->input.getMaxSize() == 4u);

    for(int segment = 0; segment < 2; ++segment) {
        control->send(dai::RecordControl::start(1, -1));
        REQUIRE(waitForStarted(*record, segment));
        input->send(makeFrame(segment));
        REQUIRE(waitForFile(framePath(dir.path, segment)));
    }
    const auto fullDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while(std::chrono::steady_clock::now() < fullDeadline && sink->input.getSize() < 4u) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    REQUIRE(sink->input.getSize() == 4u);

    control->send(dai::RecordControl::start(1, -1));
    const auto blockDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while(std::chrono::steady_clock::now() < blockDeadline) {
        const auto blocked = record->getStatus();
        if(blocked && blocked->state == dai::RecordStatus::State::STARTED && blocked->segment == 2 && sink->input.getSize() == 4u) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    const auto blocked = record->getStatus();
    REQUIRE(blocked.has_value());
    REQUIRE(blocked->state == dai::RecordStatus::State::STARTED);
    REQUIRE(blocked->segment == 2);
    REQUIRE(sink->input.getSize() == 4u);
    REQUIRE(sink->input.getMaxSize() == 4u);
    input->send(makeFrame(2));

    stopWithin(pipeline);
    REQUIRE(sink->input.getMaxSize() == 4u);
    requireStopped(*record, 2);
    CHECK(std::filesystem::is_regular_file(framePath(dir.path, 2)));
    requireClosed<dai::RecordStatus>(sink->input);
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
            std::this_thread::sleep_for(std::chrono::milliseconds(50));  // Slower than the node: the queue is full most of the time
            bool timedOut = false;
            auto message = status->get<dai::RecordStatus>(std::chrono::milliseconds(200), timedOut);
            if(message) sequences.push_back(message->getSequenceNum());
        }
    });
    bool written = true;
    for(int segment = 0; segment < segments && written; ++segment) {
        control->send(dai::RecordControl::start(1, -1));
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
    CHECK(elapsed < std::chrono::seconds(3));  // About 1 s for the undelivered messages, then they are dropped
    REQUIRE_THROWS_WITH(queue->send(std::make_shared<dai::Buffer>()), "MessageQueue was closed");
    pipeline.wait();
}
