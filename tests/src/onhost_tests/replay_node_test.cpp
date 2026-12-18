#include <algorithm>
#include <catch2/catch_all.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/Compression.hpp"
#include "depthai/utility/Serialization.hpp"
#include "opencv/ReplayInternal.hpp"
#include "utility/ReplayPlayback.hpp"

#ifdef _WIN32
    #include <process.h>
#else
    #include <sys/wait.h>
    #include <unistd.h>
#endif

using namespace std::chrono_literals;
using Catch::Matchers::ContainsSubstring;

namespace {

std::filesystem::path cacheDir() {
    static const auto dir = std::filesystem::temp_directory_path()
                            / ("depthai_replay_node_"
                               + std::to_string(
#ifdef _WIN32
                                   _getpid()
#else
                                   getpid()
#endif
                                       ));
    return dir;
}

void setEnv(const char* key, const std::string& value) {
#ifdef _WIN32
    _putenv_s(key, value.c_str());
#else
    setenv(key, value.c_str(), 1);
#endif
}

void unsetEnv(const char* key) {
#ifdef _WIN32
    _putenv_s(key, "");
#else
    unsetenv(key);
#endif
}

void resetCache() {
    const auto dir = cacheDir();
    std::filesystem::create_directories(dir);
    setEnv("DEPTHAI_REPLAY_CACHE", dir.string());
    unsetEnv("DEPTHAI_REPLAY_DECODE_MODE");
    unsetEnv("DEPTHAI_REPLAY_PERSISTENT_UPLOAD");
    dai::node::ReplayVideo::setReplayCacheLimit(32ull << 30);
    dai::node::ReplayVideo::clearReplayCache();
}

std::filesystem::path makeRoot(const std::string& name) {
    auto root = cacheDir() / "sources" / name;
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);
    return root;
}

dai::ImgTransformation pinhole(int width, int height, float fx, float fy, float cx, float cy) {
    dai::ImgTransformation transformation(static_cast<std::size_t>(width), static_cast<std::size_t>(height));
    transformation.setIntrinsicMatrix({{{fx, 0.f, cx}, {0.f, fy, cy}, {0.f, 0.f, 1.f}}});
    return transformation;
}

void writeNv12(const std::filesystem::path& path,
               std::int64_t sequence,
               int timestampMs,
               int width,
               int height,
               std::uint8_t yValue,
               const dai::ImgTransformation& transformation) {
    dai::ImgFrame frame;
    frame.setType(dai::ImgFrame::Type::NV12);
    frame.setSize(static_cast<unsigned>(width), static_cast<unsigned>(height));
    frame.setSequenceNum(sequence);
    const auto stamp = std::chrono::steady_clock::time_point(std::chrono::milliseconds(timestampMs));
    frame.setTimestamp(stamp);
    frame.setTimestampDevice(stamp);
    std::vector<std::uint8_t> data(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3 / 2, 128);
    std::fill(data.begin(), data.begin() + static_cast<std::ptrdiff_t>(width * height), yValue);
    frame.setData(data);
    frame.setTransformation(transformation);
    frame.save(path);
}

struct Spec {
    int fileSeq = 0;
    std::int64_t sequence = 0;
    int timestampMs = 0;
    std::uint8_t y = 100;
};

std::filesystem::path writeStream(const std::string& name, int width, int height, const std::vector<Spec>& frames, float fx = -1.f) {
    auto dir = makeRoot(name);
    const float focal = fx > 0.f ? fx : static_cast<float>(width) / 2.f;
    const auto transformation = pinhole(width, height, focal, focal, static_cast<float>(width) / 2.f, static_cast<float>(height) / 2.f);
    for(const auto& frame : frames) {
        writeNv12(dir / ("cam_" + std::to_string(frame.fileSeq) + ".dai"), frame.sequence, frame.timestampMs, width, height, frame.y, transformation);
    }
    return dir;
}

std::vector<std::shared_ptr<dai::ImgFrame>> collect(const std::filesystem::path& source, int count, float fps, bool loop, bool stopAtEnd) {
    dai::Pipeline pipeline(false);
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    replay->setReplayVideoFile(source);
    replay->setRunOnHost(true);
    replay->setFps(fps);
    replay->setLoop(loop);
    replay->setStopPipelineAtEnd(stopAtEnd);
    replay->setPersistentUpload(false);
    auto queue = replay->out.createOutputQueue(8, true);
    pipeline.start();
    std::vector<std::shared_ptr<dai::ImgFrame>> frames;
    frames.reserve(static_cast<std::size_t>(count));
    for(int index = 0; index < count; index++) frames.push_back(queue->get<dai::ImgFrame>());
    if(!loop && stopAtEnd)
        pipeline.wait();
    else
        pipeline.stop();
    return frames;
}

}  // namespace

TEST_CASE("A shorter stream waits for the shared span") {
    resetCache();
    const auto longer = writeStream("span-long", 64, 48, {{0, 0, 0, 10}, {1, 1, 100, 20}, {2, 2, 200, 30}, {3, 3, 300, 40}});
    const auto shorter = writeStream("span-short", 64, 48, {{0, 0, 2, 10}, {1, 1, 102, 20}, {2, 2, 202, 30}});
    dai::Pipeline pipeline(false);
    auto replayA = pipeline.create<dai::node::ReplayVideo>();
    auto replayB = pipeline.create<dai::node::ReplayVideo>();
    replayA->setReplayVideoFile(longer);
    replayB->setReplayVideoFile(shorter);
    for(auto* replay : {replayA.get(), replayB.get()}) {
        replay->setRunOnHost(true);
        replay->setLoop(true);
        replay->setStopPipelineAtEnd(false);
        replay->setPersistentUpload(false);
    }
    auto queueA = replayA->out.createOutputQueue(16, true);
    auto queueB = replayB->out.createOutputQueue(16, true);
    const auto started = std::chrono::steady_clock::now();
    pipeline.start();
    struct Sample {
        std::int64_t sequence = 0;
        long long timestampMs = 0;
        std::chrono::steady_clock::time_point arrived{};
    };
    std::vector<Sample> framesA;
    std::vector<Sample> framesB;
    const auto take = [](dai::MessageQueue& queue, std::vector<Sample>& frames) {
        auto frame = queue.tryGet<dai::ImgFrame>();
        if(frame == nullptr) return;
        frames.push_back(Sample{frame->getSequenceNum(),
                                std::chrono::duration_cast<std::chrono::milliseconds>(frame->getTimestampDevice().time_since_epoch()).count(),
                                std::chrono::steady_clock::now()});
    };
    const auto deadline = started + 5s;
    while((framesA.size() < 8 || framesB.size() < 6) && std::chrono::steady_clock::now() < deadline) {
        take(*queueA, framesA);
        take(*queueB, framesB);
        if(framesA.size() >= 8 && framesB.size() >= 6) break;
        std::this_thread::sleep_for(1ms);
    }
    pipeline.stop();
    REQUIRE(framesA.size() >= 8);
    REQUIRE(framesB.size() >= 6);
    const std::vector<std::int64_t> seqA{0, 1, 2, 3, 4, 5, 6, 7};
    const std::vector<long long> tsA{0, 100, 200, 300, 400, 500, 600, 700};
    const std::vector<std::int64_t> seqB{0, 1, 2, 4, 5, 6};
    const std::vector<long long> tsB{2, 102, 202, 402, 502, 602};
    for(int index = 0; index < 8; index++) {
        REQUIRE(framesA[static_cast<std::size_t>(index)].sequence == seqA[static_cast<std::size_t>(index)]);
        REQUIRE(framesA[static_cast<std::size_t>(index)].timestampMs == tsA[static_cast<std::size_t>(index)]);
    }
    for(int index = 0; index < 6; index++) {
        REQUIRE(framesB[static_cast<std::size_t>(index)].sequence == seqB[static_cast<std::size_t>(index)]);
        REQUIRE(framesB[static_cast<std::size_t>(index)].timestampMs == tsB[static_cast<std::size_t>(index)]);
    }
    REQUIRE(framesB[0].timestampMs - framesA[0].timestampMs == 2);
    REQUIRE(framesB[3].timestampMs - framesA[4].timestampMs == 2);
    if(framesB[2].arrived < started + 350ms) REQUIRE(framesB[3].arrived >= started + 350ms);
}

TEST_CASE("TR-18 a non-persistent entry is removed when the pipeline is destroyed") {
    resetCache();
    const auto source = writeStream("drop", 64, 48, {{0, 0, 0, 10}});
    auto frames = collect(source, 1, 0.f, false, false);
    REQUIRE(frames[0] != nullptr);
    REQUIRE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
}

TEST_CASE("S8 eviction") {
    resetCache();
    auto makeLarge = [](const std::string& name, std::uint8_t salt) {
        auto dir = makeRoot(name);
        const auto transformation = pinhole(640, 480, 320.f, 320.f, 320.f, 240.f);
        for(int index = 0; index < 8; index++) {
            writeNv12(dir / ("cam_" + std::to_string(index) + ".dai"), index, index * 100, 640, 480, static_cast<std::uint8_t>(index + salt), transformation);
        }
        return dir;
    };
    const auto sourceA = makeLarge("evict-a", 1);
    const auto sourceB = makeLarge("evict-b", 40);
    const auto sourceC = makeLarge("evict-c", 80);
    auto play = [](const std::filesystem::path& source) {
        dai::Pipeline pipeline(false);
        auto replay = pipeline.create<dai::node::ReplayVideo>();
        replay->setReplayVideoFile(source);
        replay->setRunOnHost(true);
        replay->setPersistentUpload(true);
        replay->setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
        replay->setFps(0.f);
        replay->setLoop(false);
        replay->setStopPipelineAtEnd(false);
        auto queue = replay->out.createOutputQueue();
        pipeline.start();
        REQUIRE(queue->get<dai::ImgFrame>() != nullptr);
        pipeline.stop();
    };
    const auto hashA = dai::replay::sha1OfDirectory(sourceA);
    const auto hashB = dai::replay::sha1OfDirectory(sourceB);
    const auto hashC = dai::replay::sha1OfDirectory(sourceC);
    play(sourceA);
    std::uint64_t decoded = 0;
    for(const auto& entry : dai::node::ReplayVideo::getReplayCacheInfo().entries) {
        if(entry.kind == dai::ReplayCacheKind::DECODED && entry.sourceHash == hashA) decoded = entry.sizeBytes;
    }
    REQUIRE(decoded > 1);
    resetCache();
    const auto twoFit = decoded * 2 + decoded / 2;
    dai::node::ReplayVideo::setReplayCacheLimit(twoFit);
    auto hashes = []() {
        std::vector<std::string> values;
        for(const auto& entry : dai::node::ReplayVideo::getReplayCacheInfo().entries) {
            if(entry.kind == dai::ReplayCacheKind::SOURCE) values.push_back(entry.sourceHash);
        }
        std::sort(values.begin(), values.end());
        return values;
    };
    play(sourceA);
    std::this_thread::sleep_for(5ms);
    play(sourceB);
    std::this_thread::sleep_for(5ms);
    auto has = [&](const std::string& hash) {
        const auto present = hashes();
        return std::find(present.begin(), present.end(), hash) != present.end();
    };
    play(sourceC);
    REQUIRE_FALSE(has(hashA));
    REQUIRE(has(hashB));
    REQUIRE(has(hashC));

    std::this_thread::sleep_for(5ms);
    play(sourceB);
    REQUIRE_FALSE(has(hashA));
    REQUIRE(has(hashB));
    REQUIRE(has(hashC));

    std::this_thread::sleep_for(5ms);
    play(sourceA);
    REQUIRE(has(hashA));
    REQUIRE(has(hashB));
    REQUIRE_FALSE(has(hashC));

    dai::node::ReplayVideo::setReplayCacheLimit(decoded / 2);
    dai::Pipeline tooBig(false);
    auto replay = tooBig.create<dai::node::ReplayVideo>();
    replay->setReplayVideoFile(sourceC);
    replay->setRunOnHost(true);
    replay->setPersistentUpload(false);
    replay->setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
    REQUIRE_THROWS_WITH(tooBig.start(), ContainsSubstring("Replay cache needs"));
    REQUIRE(has(hashA));
    REQUIRE(has(hashB));
    REQUIRE_FALSE(has(hashC));

    dai::node::ReplayVideo::setReplayCacheLimit(twoFit);
    dai::Pipeline both(false);
    auto nodeA = both.create<dai::node::ReplayVideo>();
    auto nodeC = both.create<dai::node::ReplayVideo>();
    for(auto* node : {nodeA.get(), nodeC.get()}) {
        node->setRunOnHost(true);
        node->setPersistentUpload(true);
        node->setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
        node->setFps(0.f);
        node->setLoop(false);
        node->setStopPipelineAtEnd(false);
    }
    nodeA->setReplayVideoFile(sourceA);
    nodeC->setReplayVideoFile(sourceC);
    auto queueA = nodeA->out.createOutputQueue();
    auto queueC = nodeC->out.createOutputQueue();
    both.start();
    REQUIRE(queueA->get<dai::ImgFrame>() != nullptr);
    REQUIRE(queueC->get<dai::ImgFrame>() != nullptr);
    both.stop();
    REQUIRE(has(hashA));
    REQUIRE_FALSE(has(hashB));
    REQUIRE(has(hashC));
}

TEST_CASE("record config replayOnEnd roundtrips") {
    dai::RecordConfig config;
    config.outputDir = ".";
    nlohmann::json written = config;
    REQUIRE_FALSE(written.contains("replayOnEnd"));
    auto missing = written.get<dai::RecordConfig>();
    REQUIRE_FALSE(missing.replayOnEnd.has_value());

    config.replayOnEnd = dai::HolisticReplayOnEnd::STOP;
    written = config;
    REQUIRE(written.at("replayOnEnd") == "stop");
    auto parsed = written.get<dai::RecordConfig>();
    REQUIRE(parsed.replayOnEnd == dai::HolisticReplayOnEnd::STOP);

    written["replayOnEnd"] = "nothing";
    REQUIRE(written.get<dai::RecordConfig>().replayOnEnd == dai::HolisticReplayOnEnd::NOTHING);
    written["replayOnEnd"] = "sideways";
    REQUIRE_THROWS_WITH(written.get<dai::RecordConfig>(), ContainsSubstring("loop, stop, or nothing"));
    REQUIRE(dai::holisticReplayOnEndFromString(" STOP ") == dai::HolisticReplayOnEnd::STOP);
}

TEST_CASE("enableHolisticReplay accepts an optional onEnd") {
    const auto root = makeRoot("holistic-on-end");
    dai::Pipeline pipeline(false);
    pipeline.enableHolisticReplay(root.string(), dai::HolisticReplayOnEnd::NOTHING);
    REQUIRE(pipeline.isHolisticReplayEnabled());
    pipeline.enableHolisticReplay(root.string());
    REQUIRE(pipeline.isHolisticReplayEnabled());
}

TEST_CASE("Replay conversion respects padded planes and rejects short payloads", "[spec-quick]") {
    const auto type = GENERATE(
        dai::ImgFrame::Type::GRAY8, dai::ImgFrame::Type::RGB888i, dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::YUV420p);
    auto tight = std::make_shared<dai::ImgFrame>();
    tight->setType(type);
    tight->setSize(4, 4);
    const bool color = type == dai::ImgFrame::Type::RGB888i || type == dai::ImgFrame::Type::BGR888i;
    const int rowBytes = color ? 12 : 4;
    std::vector<std::uint8_t> tightBytes(color ? 48 : type == dai::ImgFrame::Type::GRAY8 ? 16 : 24);
    for(std::size_t index = 0; index < tightBytes.size(); ++index) tightBytes[index] = static_cast<std::uint8_t>(40 + index * 3);
    tight->setData(tightBytes);
    auto padded = std::make_shared<dai::ImgFrame>();
    padded->setType(type);
    padded->setSize(4, 4);
    padded->fb.stride = static_cast<unsigned>(rowBytes + 4);
    padded->fb.p1Offset = 3;
    std::vector<std::uint8_t> paddedBytes(128, 255);
    for(int row = 0; row < 4; ++row) {
        std::copy_n(tightBytes.begin() + static_cast<std::size_t>(row * rowBytes),
                    rowBytes,
                    paddedBytes.begin() + 3 + static_cast<std::size_t>(row) * padded->fb.stride);
    }
    std::size_t end = 3 + 3 * static_cast<std::size_t>(padded->fb.stride) + static_cast<std::size_t>(rowBytes);
    if(type == dai::ImgFrame::Type::NV12) {
        padded->fb.p2Offset = 64;
        for(int row = 0; row < 2; ++row) {
            std::copy_n(tightBytes.begin() + 16 + static_cast<std::size_t>(row * 4), 4, paddedBytes.begin() + 64 + static_cast<std::size_t>(row * 8));
        }
        end = 76;
    } else if(type == dai::ImgFrame::Type::YUV420p) {
        padded->fb.p2Offset = 64;
        padded->fb.p3Offset = 80;
        for(int row = 0; row < 2; ++row) {
            std::copy_n(tightBytes.begin() + 16 + static_cast<std::size_t>(row * 2), 2, paddedBytes.begin() + 64 + static_cast<std::size_t>(row * 4));
            std::copy_n(tightBytes.begin() + 20 + static_cast<std::size_t>(row * 2), 2, paddedBytes.begin() + 80 + static_cast<std::size_t>(row * 4));
        }
        end = 86;
    }
    paddedBytes.resize(end);
    padded->setData(paddedBytes);
    const auto bytesOf = [](const std::shared_ptr<dai::ImgFrame>& frame) {
        const auto data = frame->getData();
        return std::vector<std::uint8_t>(data.begin(), data.end());
    };
    REQUIRE(bytesOf(dai::replay::convertPixels(padded, type, 4, 4)) == bytesOf(dai::replay::convertPixels(tight, type, 4, 4)));
    paddedBytes.pop_back();
    padded->setData(std::move(paddedBytes));
    REQUIRE_THROWS_WITH(dai::replay::convertPixels(padded, type, 4, 4), ContainsSubstring("payload"));
}

TEST_CASE("Replay color conversion of YUV frames matches ImgFrame::getCvFrame", "[spec-quick]") {
    const auto type = GENERATE(dai::ImgFrame::Type::NV12, dai::ImgFrame::Type::YUV420p);
    const auto outType = GENERATE(dai::ImgFrame::Type::BGR888i, dai::ImgFrame::Type::RGB888i);
    constexpr int width = 64;
    constexpr int height = 48;
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(width * height * 3 / 2));
    for(std::size_t index = 0; index < bytes.size(); ++index) bytes[index] = static_cast<std::uint8_t>((index * 7 + index / width * 13) & 255);
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(width, height);
    frame->fb.stride = width;
    frame->fb.p2Offset = width * height;
    frame->fb.p3Offset = type == dai::ImgFrame::Type::NV12 ? width * height : width * height * 5 / 4;
    frame->setData(bytes);
    cv::Mat expected = frame->getCvFrame();
    if(outType == dai::ImgFrame::Type::RGB888i) cv::cvtColor(expected, expected, cv::COLOR_BGR2RGB);
    const auto converted = dai::replay::convertPixels(frame, outType, width, height);
    REQUIRE(converted->getType() == outType);
    const auto data = converted->getData();
    REQUIRE(data.size() == expected.total() * expected.elemSize());
    int worst = 0;
    for(std::size_t index = 0; index < data.size(); ++index)
        worst = std::max(worst, std::abs(static_cast<int>(data[index]) - static_cast<int>(expected.data[index])));
    CHECK(worst <= 1);
}

TEST_CASE("Resize without metadata keeps an output-sized identity", "[spec-quick]") {
    resetCache();
    const auto source = makeRoot("identity-resize");
    REQUIRE(cv::imwrite((source / "cam_0.png").string(), cv::Mat(48, 64, CV_8UC3, cv::Scalar(50, 100, 150))));
    dai::Pipeline pipeline(false);
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    replay->setSource(source).setRunOnHost(true).setSize(32, 24).setLoop(false).setStopPipelineAtEnd(false);
    auto queue = replay->out.createOutputQueue();
    pipeline.start();
    auto frame = queue->get<dai::ImgFrame>();
    REQUIRE(frame->transformation.getSize().first == 32);
    REQUIRE(frame->transformation.getSize().second == 24);
    pipeline.stop();
}

TEST_CASE("Replay checks the raw recording marker in either directory", "[spec-quick]") {
    resetCache();
    const bool parent = GENERATE(false, true);
    const auto root = makeRoot("open-marker");
    const auto frames = root / "frames";
    std::filesystem::create_directory(frames);
    writeNv12(frames / "cam_0.dai", 0, 0, 64, 48, 80, pinhole(64, 48, 32, 32, 32, 24));
    const auto marker = (parent ? root : frames) / ".dai_closed_cam";
    std::ofstream(marker) << "open";
    {
        dai::Pipeline pipeline(false);
        auto replay = pipeline.create<dai::node::ReplayVideo>();
        replay->setSource(frames).setRunOnHost(true);
        REQUIRE_THROWS_WITH(pipeline.start(), ContainsSubstring("recording is still open"));
    }
    std::ofstream(marker) << "closed";
    REQUIRE(collect(frames, 1, 30, false, false).size() == 1);
}

TEST_CASE("A later false persistence setter removes this start's cache entries", "[spec-quick]") {
    resetCache();
    const auto source = writeStream("toggle-persistent", 64, 48, {{0, 0, 0, 50}});
    {
        dai::Pipeline pipeline(false);
        auto replay = pipeline.create<dai::node::ReplayVideo>();
        replay->setSource(source).setRunOnHost(true).setLoop(false).setStopPipelineAtEnd(false).setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
        replay->setPersistentUpload(true).setPersistentUpload(false);
        auto queue = replay->out.createOutputQueue();
        pipeline.start();
        REQUIRE(queue->get<dai::ImgFrame>());
        REQUIRE_FALSE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
        pipeline.stop();
        REQUIRE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
    }
    REQUIRE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
    dai::Pipeline metadataPipeline(false);
    auto metadata = metadataPipeline.create<dai::node::ReplayMetadataOnly>();
    metadata->setPersistentUpload(true).setPersistentUpload(false);
    REQUIRE_FALSE(metadata->getPersistentUpload());
}

TEST_CASE("A fast fps waits for the shared span before the next pass", "[spec-quick]") {
    resetCache();
    const auto source = writeStream("sentinel-neighbor", 64, 48, {{0, 0, 0, 50}, {1, 1, 100, 90}});
    const auto stamp = [](const std::shared_ptr<dai::ImgFrame>& frame) {
        return std::chrono::duration_cast<std::chrono::milliseconds>(frame->getTimestampDevice().time_since_epoch()).count();
    };
    const auto frames = collect(source, 3, 999.95f, true, false);
    REQUIRE(frames[0]->getSequenceNum() == 0);
    REQUIRE(frames[1]->getSequenceNum() == 1);
    REQUIRE(frames[2]->getSequenceNum() == 2);
    REQUIRE(stamp(frames[0]) == 0);
    REQUIRE(stamp(frames[1]) == 100);
    REQUIRE(stamp(frames[2]) == 101);
}

TEST_CASE("A failed host cache begin can be retried", "[spec-quick]") {
    resetCache();
    dai::replay::CacheSlotRequest request;
    request.key = "begin-failure";
    request.sourceHash = request.key;
    request.ownsFiles = true;
    request.sizeBytes = 8;
    dai::node::ReplayVideo::setReplayCacheLimit(4);
    REQUIRE_THROWS_WITH(dai::replay::beginCacheEntry(1, 1, false, request), ContainsSubstring("Replay cache needs"));
    dai::node::ReplayVideo::setReplayCacheLimit(32ull << 30);
    auto retry = std::async(std::launch::async, [&] { return dai::replay::beginCacheEntry(1, 1, false, request); });
    const bool ready = retry.wait_for(1s) == std::future_status::ready;
    if(!ready) dai::replay::abortCacheEntry(request.key);
    const auto slot = retry.get();
    dai::replay::abortCacheEntry(request.key);
    REQUIRE(ready);
    REQUIRE_FALSE(slot.hit);
}

TEST_CASE("Interleaved pipeline preparation keeps separate cache leases", "[spec-quick]") {
    resetCache();
    const bool creatorStopsFirst = GENERATE(false, true);
    const auto source = writeStream("interleaved-tokens", 64, 48, {{0, 0, 0, 50}, {1, 1, 100, 90}});
    {
        dai::Pipeline creator(false);
        dai::Pipeline other(false);
        const auto add = [&](dai::Pipeline& pipeline) {
            auto replay = pipeline.create<dai::node::ReplayVideo>();
            replay->setSource(source).setRunOnHost(true).setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE).setFps(10);
            return replay;
        };
        auto first = add(creator);
        auto middle = add(other);
        auto last = add(creator);
        first->setPersistentUpload(false);
        middle->setPersistentUpload(false);
        last->setPersistentUpload(false);
        auto firstQueue = first->out.createOutputQueue();
        auto middleQueue = middle->out.createOutputQueue();
        auto lastQueue = last->out.createOutputQueue();
        first->buildStage1();
        middle->buildStage1();
        last->buildStage1();
        creator.start();
        other.start();
        REQUIRE(firstQueue->get<dai::ImgFrame>());
        REQUIRE(middleQueue->get<dai::ImgFrame>());
        REQUIRE(lastQueue->get<dai::ImgFrame>());
        (creatorStopsFirst ? creator : other).stop();
        const auto afterOneStop = dai::node::ReplayVideo::getReplayCacheInfo();
        REQUIRE_FALSE(afterOneStop.entries.empty());
        for(const auto& entry : afterOneStop.entries) REQUIRE(entry.inUse);
        (creatorStopsFirst ? other : creator).stop();
        REQUIRE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
    }
    REQUIRE(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
}

TEST_CASE("A failed persistent cache commit does not leave a ghost cache hit", "[spec-quick]") {
    resetCache();
    dai::replay::CacheSlotRequest request;
    request.key = "commit-failure";
    request.sourceHash = request.key;
    request.ownsFiles = true;
    request.sizeBytes = 4;
    const auto slot = dai::replay::beginCacheEntry(1, 101, true, request);
    std::ofstream(slot.path / "data") << "test";
    const auto blocked = cacheDir() / "index.json.tmp";
    std::filesystem::create_directory(blocked);
    REQUIRE_THROWS(dai::replay::commitCacheEntry(1, 101, true, request));
    dai::replay::abortCacheEntry(request.key);
    std::filesystem::remove_all(blocked);
    REQUIRE(dai::replay::readCacheInfo().entries.empty());
    const auto retry = dai::replay::beginCacheEntry(2, 102, true, request);
    REQUIRE_FALSE(retry.hit);
    std::ofstream(retry.path / "data") << "test";
    dai::replay::commitCacheEntry(2, 102, true, request);
    dai::replay::releaseReplayNode(2, 102);
    std::filesystem::create_directory(blocked);
    REQUIRE_THROWS(dai::replay::beginCacheEntry(3, 103, false, request));
    std::filesystem::remove_all(blocked);
    const auto info = dai::replay::readCacheInfo();
    REQUIRE(info.entries.size() == 1);
    REQUIRE_FALSE(info.entries[0].inUse);
    dai::node::ReplayVideo::clearReplayCache();
}

#ifndef _WIN32
TEST_CASE("Cache holds of a process that died do not keep its entries in use", "[spec-quick]") {
    resetCache();
    const auto holdInDeadProcess = [](const std::string& key) {
        const pid_t child = fork();
        REQUIRE(child >= 0);
        if(child == 0) {
            int code = 1;
            try {
                dai::replay::CacheSlotRequest request;
                request.key = key;
                request.sourceHash = key;
                request.ownsFiles = true;
                request.sizeBytes = 4;
                const auto slot = dai::replay::beginCacheEntry(1, 1, true, request);
                std::ofstream(slot.path / "data") << "test";
                dai::replay::commitCacheEntry(1, 1, true, request);
                code = 0;
            } catch(...) {
            }
            _exit(code);
        }
        int status = 0;
        REQUIRE(waitpid(child, &status, 0) == child);
        REQUIRE(WIFEXITED(status));
        REQUIRE(WEXITSTATUS(status) == 0);
    };

    holdInDeadProcess("dead-holder-clear");
    const auto info = dai::node::ReplayVideo::getReplayCacheInfo();
    REQUIRE(info.entries.size() == 1);
    CHECK_FALSE(info.entries[0].inUse);
    dai::node::ReplayVideo::clearReplayCache();
    CHECK(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());

    holdInDeadProcess("dead-holder-evict");
    dai::node::ReplayVideo::setReplayCacheLimit(4);
    dai::replay::CacheSlotRequest request;
    request.key = "after-dead-holder";
    request.sourceHash = request.key;
    request.ownsFiles = true;
    request.sizeBytes = 4;
    const auto slot = dai::replay::beginCacheEntry(2, 2, false, request);
    dai::replay::abortCacheEntry(request.key);
    CHECK_FALSE(slot.hit);
    CHECK(dai::node::ReplayVideo::getReplayCacheInfo().entries.empty());
    dai::node::ReplayVideo::setReplayCacheLimit(32ull << 30);
}
#endif

#ifndef _WIN32
TEST_CASE("Two processes that create the same cache entry at once leave one entry", "[spec-quick]") {
    resetCache();
    dai::replay::CacheSlotRequest request;
    request.key = "two-process-entry";
    request.kind = dai::ReplayCacheKind::DECODED;
    request.sourceHash = request.key;
    request.ownsFiles = true;
    request.sizeBytes = 4;
    int begun[2];
    int go[2];
    REQUIRE(pipe(begun) == 0);
    REQUIRE(pipe(go) == 0);
    std::vector<pid_t> children;
    for(int child = 0; child < 2; child++) {
        const pid_t pid = fork();
        REQUIRE(pid >= 0);
        if(pid == 0) {
            int code = 1;
            try {
                const auto slot = dai::replay::beginCacheEntry(1, 1, true, request);
                std::ofstream(slot.path / "data") << "test";
                char byte = 1;
                if(write(begun[1], &byte, 1) == 1 && read(go[0], &byte, 1) == 1) {
                    const auto stored = dai::replay::commitCacheEntry(1, 1, true, request);
                    std::ifstream in(stored / "data");
                    std::string text;
                    in >> text;
                    dai::replay::releaseReplayNode(1, 1);
                    code = (!slot.hit && text == "test") ? 0 : 2;
                }
            } catch(...) {
            }
            _exit(code);
        }
        children.push_back(pid);
    }
    char byte = 0;
    REQUIRE(read(begun[0], &byte, 1) == 1);
    REQUIRE(read(begun[0], &byte, 1) == 1);
    const char both[2] = {1, 1};
    REQUIRE(write(go[1], both, 2) == 2);
    for(const auto pid : children) {
        int status = 0;
        REQUIRE(waitpid(pid, &status, 0) == pid);
        REQUIRE(WIFEXITED(status));
        CHECK(WEXITSTATUS(status) == 0);
    }
    for(const int fd : {begun[0], begun[1], go[0], go[1]}) close(fd);
    const auto info = dai::node::ReplayVideo::getReplayCacheInfo();
    REQUIRE(info.entries.size() == 1);
    CHECK(info.entries[0].key == request.key);
    CHECK_FALSE(info.entries[0].inUse);
    CHECK(info.usedBytes == 4);
    for(const auto& item : std::filesystem::directory_iterator(cacheDir())) CHECK(item.path().extension() != ".partial");
}
#endif

TEST_CASE("Archive selection uses root entries and metadata takes its mcap", "[spec-quick]") {
    resetCache();
    const auto source = makeRoot("entry-priority");
    std::filesystem::create_directory(source / "cam");
    for(const auto* ext : {".mp4", ".avi", ".mcap"}) std::ofstream(source / (std::string("cam") + ext)) << "placeholder";
    REQUIRE(dai::replay::resolveArchiveEntry(source, "cam", false) == source / "cam");
    REQUIRE(dai::replay::resolveArchiveEntry(source, "cam", true) == source / "cam.mcap");
    std::filesystem::remove(source / "cam");
    REQUIRE(dai::replay::resolveArchiveEntry(source, "cam", false) == source / "cam.mp4");
    std::filesystem::remove(source / "cam.mp4");
    REQUIRE(dai::replay::resolveArchiveEntry(source, "cam", false) == source / "cam.avi");
    std::filesystem::remove(source / "cam.avi");
    REQUIRE(dai::replay::resolveArchiveEntry(source, "cam", false) == source / "cam.mcap");
    std::filesystem::create_directory(source / "nested");
    std::ofstream(source / "nested" / "cam.mp4") << "not a root entry";
    std::filesystem::remove(source / "cam.mcap");
    REQUIRE_THROWS_WITH(dai::replay::resolveArchiveEntry(source, "cam", false), ContainsSubstring("missing"));
}
