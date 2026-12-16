#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <fstream>
#include <map>
#include <opencv2/imgcodecs.hpp>
#include <string>
#include <vector>

#include "../ReplayArchiveFixture.hpp"
#include "depthai/depthai.hpp"
#include "depthai/schemas/ImgFrame.pb.h"
#include "opencv/ReplayInternal.hpp"
#include "utility/RecordReplayImpl.hpp"

namespace {

std::shared_ptr<dai::Device> openRvc4() {
    for(const auto& info : dai::Device::getAllAvailableDevices()) {
        if(info.platform == X_LINK_RVC4) return std::make_shared<dai::Device>(info);
    }
    return nullptr;
}

struct RestoreLimit {
    std::shared_ptr<dai::Device>& device;
    std::uint64_t limit;
    ~RestoreLimit() {
        try {
            if(device && !device->isClosed()) device->setReplayCacheLimit(limit);
        } catch(const std::exception&) {
        }
    }
};

struct AbortUpload {
    std::shared_ptr<dai::Device> device;
    std::string hash;
    ~AbortUpload() {
        try {
            device->replayCacheAbort(hash);
        } catch(const std::exception&) {
        }
    }
};

std::uint64_t directoryBytes(const std::filesystem::path& path) {
    std::uint64_t bytes = 0;
    for(const auto& item : std::filesystem::directory_iterator(path)) {
        if(item.is_regular_file() && item.path().filename().string().front() != '.') bytes += item.file_size();
    }
    return bytes;
}

void writeImages(const std::filesystem::path& root, const std::string& extension) {
    for(const auto number : {10, 30, 2}) {
        const int value = number == 2 ? 40 : number == 10 ? 100 : 160;
        const auto path = root / ("cam_" + std::to_string(number) + extension);
        if(extension == ".dai") {
            dai::ImgFrame frame;
            frame.setType(dai::ImgFrame::Type::NV12);
            frame.setSize(18, 10);
            frame.setSequenceNum(number);
            const auto time = std::chrono::steady_clock::time_point(std::chrono::milliseconds(number * 10));
            frame.setTimestamp(time);
            frame.setTimestampDevice(time);
            std::vector<std::uint8_t> bytes(18 * 10 * 3 / 2, 128);
            std::fill_n(bytes.begin(), 18 * 10, static_cast<std::uint8_t>(value));
            frame.setData(bytes);
            frame.save(path);
        } else {
            REQUIRE(cv::imwrite(path.string(), cv::Mat(10, 18, CV_8UC3, cv::Scalar(value, value, value))));
        }
    }
    std::ofstream(root / "readme.txt") << "included in the directory hash: " << root.string();
    std::ofstream(root / ".hidden") << "not uploaded";
    std::filesystem::create_directory(root / "nested");
    std::ofstream(root / "nested" / "another_1.png") << "not a direct frame";
}

void receive(const std::shared_ptr<dai::MessageQueue>& queue, bool recorded) {
    int previous = -100;
    const std::vector<std::int64_t> sequences = recorded ? std::vector<std::int64_t>{2, 10, 30} : std::vector<std::int64_t>{0, 1, 2};
    for(const auto sequence : sequences) {
        bool timeout = false;
        const auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timeout);
        REQUIRE_FALSE(timeout);
        REQUIRE(frame);
        REQUIRE(frame->getWidth() == 18);
        REQUIRE(frame->getHeight() == 10);
        REQUIRE(frame->getType() == dai::ImgFrame::Type::NV12);
        REQUIRE(frame->getSequenceNum() == sequence);
        REQUIRE_FALSE(frame->getData().empty());
        const int value = frame->getData()[frame->fb.p1Offset];
        REQUIRE(value > previous + 20);
        previous = value;
    }
}

}  // namespace

TEST_CASE("RVC4 cache limit dispatches its uint64 argument and persists", "[directory][cache][rvc4]") {
    auto device = openRvc4();
    if(!device) SKIP("No RVC4 connected");
    const auto before = device->getReplayCacheInfo();
    RestoreLimit restore{device, before.limitBytes};
    for(const std::uint64_t limit : {std::uint64_t{0}, std::uint64_t{16} << 30}) {
        device->setReplayCacheLimit(limit);
        const auto after = device->getReplayCacheInfo();
        REQUIRE(after.limitBytes == limit);
        REQUIRE(after.usedBytes == before.usedBytes);
        REQUIRE(after.entries.size() == before.entries.size());
    }
    device->close();
    device = openRvc4();
    REQUIRE(device);
    REQUIRE(device->getReplayCacheInfo().limitBytes == (std::uint64_t{16} << 30));
}

TEST_CASE("RVC4 replays unpacked host directories and reuses their content hash", "[directory][cache][rvc4]") {
    const auto extension = GENERATE(".jpg", ".png", ".dai");
    const auto mode = GENERATE(dai::ReplayDecodeMode::STREAM, dai::ReplayDecodeMode::PRE_DECODE);
    replaytest::Directory source;
    // A directory's name must not select archive decoding.
    const auto frames = source.path / "frames.tar";
    std::filesystem::create_directory(frames);
    writeImages(frames, extension);
    const auto hash = dai::replay::sha1OfDirectory(frames);
    const auto bytes = directoryBytes(frames);
    {
        auto device = openRvc4();
        if(!device) SKIP("No RVC4 connected");
        dai::Pipeline pipeline(device);
        std::vector<std::shared_ptr<dai::MessageQueue>> queues;
        for(int index = 0; index < 2; ++index) {
            auto replay = pipeline.create<dai::node::ReplayVideo>();
            replay->setSource(frames).setRunOnHost(false).setLoop(false).setStopPipelineAtEnd(false).setFps(30).setDecodeMode(mode);
            replay->setPersistentUpload(true).setOutFrameType(dai::ImgFrame::Type::NV12);
            queues.push_back(replay->out.createOutputQueue(8, true));
        }
        pipeline.start();
        for(const auto& queue : queues) receive(queue, std::string(extension) == ".dai");
        const auto info = device->getReplayCacheInfo();
        REQUIRE(std::count_if(info.entries.begin(),
                              info.entries.end(),
                              [&](const auto& entry) { return entry.kind == dai::ReplayCacheKind::SOURCE && entry.sourceHash == hash; })
                == 1);
        const auto entry = std::find_if(info.entries.begin(), info.entries.end(), [&](const auto& value) {
            return value.kind == dai::ReplayCacheKind::SOURCE && value.sourceHash == hash;
        });
        REQUIRE(entry != info.entries.end());
        REQUIRE(entry->sizeBytes == bytes);
        REQUIRE(entry->inUse);
        device->clearReplayCache();
        REQUIRE(std::get<0>(device->replayCacheQuery(hash)));
        pipeline.stop();
    }
    {
        auto device = openRvc4();
        REQUIRE(device);
        const auto present = device->replayCacheQuery(hash);
        REQUIRE(std::get<0>(present));
        REQUIRE(std::get<2>(present) == bytes);
        dai::Pipeline pipeline(device);
        auto replay = pipeline.create<dai::node::ReplayVideo>();
        replay->setSource(frames).setRunOnHost(false).setLoop(false).setStopPipelineAtEnd(false).setFps(30).setDecodeMode(mode);
        replay->setOutFrameType(dai::ImgFrame::Type::NV12);
        auto queue = replay->out.createOutputQueue(8, true);
        pipeline.start();
        receive(queue, std::string(extension) == ".dai");
        pipeline.stop();
    }
    std::ofstream(frames / "readme.txt", std::ios::app) << "changed";
    const auto changed = dai::replay::sha1OfDirectory(frames);
    REQUIRE(changed != hash);
    {
        auto device = openRvc4();
        REQUIRE(device);
        dai::Pipeline pipeline(device);
        std::vector<std::shared_ptr<dai::MessageQueue>> queues;
        for(int index = 0; index < 2; ++index) {
            auto replay = pipeline.create<dai::node::ReplayVideo>();
            replay->setSource(frames).setRunOnHost(false).setLoop(false).setStopPipelineAtEnd(false).setFps(30).setDecodeMode(mode);
            replay->setOutFrameType(dai::ImgFrame::Type::NV12);
            queues.push_back(replay->out.createOutputQueue(8, true));
        }
        pipeline.start();
        for(const auto& queue : queues) receive(queue, std::string(extension) == ".dai");
        pipeline.stop();
    }
    auto device = openRvc4();
    REQUIRE(device);
    REQUIRE(std::get<0>(device->replayCacheQuery(changed)));
    REQUIRE(std::get<0>(device->replayCacheQuery(hash)));
    device->clearReplayCache();
    REQUIRE_FALSE(std::get<0>(device->replayCacheQuery(changed)));
    REQUIRE_FALSE(std::get<0>(device->replayCacheQuery(hash)));
}

TEST_CASE("RVC4 directory replay uses automatic and explicit metadata sidecars", "[directory][metadata][rvc4]") {
    const bool explicitMetadata = GENERATE(false, true);
    const bool persistent = GENERATE(false, true);
    const auto mode = GENERATE(dai::ReplayDecodeMode::STREAM, dai::ReplayDecodeMode::PRE_DECODE);
    replaytest::Directory source;
    const auto frames = source.path / "frames";
    std::filesystem::create_directory(frames);
    writeImages(frames, ".png");
    const auto writeMetadata = [](const std::filesystem::path& path, int firstSequence) {
        dai::utility::ByteRecorder recorder;
        recorder.init<dai::proto::img_frame::ImgFrame>(path.string(), dai::RecordConfig::CompressionLevel::NONE, "video");
        for(int index = 0; index < 3; ++index) {
            dai::ImgFrame frame;
            frame.setType(dai::ImgFrame::Type::NV12);
            frame.setSize(18, 10);
            frame.setSequenceNum(firstSequence + index);
            const auto time = std::chrono::steady_clock::time_point(std::chrono::milliseconds(1000 + index * 100));
            frame.setTimestamp(time);
            frame.setTimestampDevice(time);
            recorder.write(frame.serializeProto(true));
        }
        recorder.close();
    };
    writeMetadata(frames / "cam.mcap", 100);
    const auto external = source.path / "external.mcap";
    if(explicitMetadata) writeMetadata(external, 200);
    {
        auto device = openRvc4();
        if(!device) SKIP("No RVC4 connected");
        dai::Pipeline pipeline(device);
        auto replay = pipeline.create<dai::node::ReplayVideo>();
        replay->setSource(frames).setRunOnHost(false).setLoop(false).setStopPipelineAtEnd(false).setDecodeMode(mode);
        replay->setPersistentUpload(persistent);
        if(explicitMetadata) replay->setMetadataFile(external);
        auto queue = replay->out.createOutputQueue(8, true);
        pipeline.start();
        for(int index = 0; index < 3; ++index) {
            bool timeout = false;
            const auto frame = queue->get<dai::ImgFrame>(std::chrono::seconds(5), timeout);
            REQUIRE_FALSE(timeout);
            REQUIRE(frame);
            REQUIRE(frame->getSequenceNum() == (explicitMetadata ? 200 : 100) + index);
            REQUIRE(frame->getTimestampDevice() == std::chrono::steady_clock::time_point(std::chrono::milliseconds(1000 + index * 100)));
        }
        pipeline.stop();
    }
    auto device = openRvc4();
    REQUIRE(device);
    REQUIRE(std::get<0>(device->replayCacheQuery(dai::replay::sha1OfDirectory(frames))) == persistent);
    if(explicitMetadata) REQUIRE(std::get<0>(device->replayCacheQuery(dai::replay::sha1OfFile(external))) == persistent);
    device->clearReplayCache();
}
