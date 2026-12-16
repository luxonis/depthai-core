extern "C" const char* __asan_default_options() {
    return "detect_container_overflow=0";
}

#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "../../../helpers/replay_test_support.hpp"

TEST_CASE("data replay helpers", "[replay][data]") {
    const auto abc = test_hash::sha1Hex(std::vector<std::uint8_t>{'a', 'b', 'c'});
    CHECK(abc == "a9993e364706816aba3e25717850c26c9cd0d89d");

    replay_test::TempDir dir;
    std::ofstream(dir.path / "a", std::ios::binary) << "1";
    std::ofstream(dir.path / "b", std::ios::binary) << "2";
    const std::vector<std::uint8_t> blob{'a', 0, '1', 'b', 0, '2'};
    CHECK(replay_test::hashDir(dir.path) == test_hash::sha1Hex(blob));

    const auto bytes = replay_test::makeDaiFrame(dir.path / "cam_0.dai", 64, 48, 0, 0, dai::ImgFrame::Type::NV12);
    auto loaded = record_test::loadImg(dir.path / "cam_0.dai");
    CHECK(loaded->getSequenceNum() == 0);
    CHECK(loaded->getWidth() == 64);
    CHECK(loaded->getHeight() == 48);
    CHECK(replay_test::pixelsEqual(*loaded, bytes, 64, 48, dai::ImgFrame::Type::NV12));

    replay_test::makeDaiDir(dir.path / "flat", 64, 48, replay_test::rangeSeq(3), replay_test::rangeTs(3));
    const auto archive = replay_test::makeTar(dir.path / "flat.tar", dir.path / "flat", replay_test::TarKind::FLAT);
    const auto names = dai::utility::filenamesInArchive(archive);
    CHECK(std::find(names.begin(), names.end(), "./cam_0.dai") != names.end());
    CHECK(std::find(names.begin(), names.end(), "./cam_1.dai") != names.end());
    CHECK(std::find(names.begin(), names.end(), "./cam_2.dai") != names.end());

    if(!replay_test::replayDataAvailable()) SKIP("needs the generated data");
    std::ifstream input(replay_test::replayDataRoot() / "expected_meanY.json");
    REQUIRE(input);
    nlohmann::json means;
    input >> means;
    for(const char* name : {"plain_h264.mp4", "plain_h265.mp4", "plain_ffv1.avi", "plain_mjpeg.mp4"}) {
        cv::VideoCapture capture((replay_test::replayDataRoot() / name).string());
        REQUIRE(capture.isOpened());
        CHECK(static_cast<int>(capture.get(cv::CAP_PROP_FRAME_COUNT)) == 30);
        const auto listed = means.at(name).get<std::vector<double>>();
        REQUIRE(listed.size() == 30);
        const double tol = std::string(name) == "plain_ffv1.avi" ? 0.01 : 2.0;
        for(int n = 0; n < 30; ++n) {
            CHECK(std::fabs(listed[static_cast<std::size_t>(n)] - (16.0 + 7.0 * n)) <= tol);
        }
    }
}

#include <cctype>
#include <limits>

using Catch::Matchers::ContainsSubstring;
using record_test::LineLevel;
using record_test::loadImg;
using record_test::timestampMs;
using replay_test::CacheKind;
using replay_test::checkArrivals;
using replay_test::checkNodeGaps;
using replay_test::clearHostCache;
using replay_test::copyFile;
using replay_test::DecodeMode;
using replay_test::FrameFill;
using replay_test::getHostCacheInfo;
using replay_test::hashDir;
using replay_test::HostCacheGuard;
using replay_test::HostReplay;
using replay_test::Location;
using replay_test::makeDaiDir;
using replay_test::makeDaiFrame;
using replay_test::makeMcap;
using replay_test::makeS1;
using replay_test::makeTar;
using replay_test::meanY;
using replay_test::near;
using replay_test::pixelsEqual;
using replay_test::rangeSeq;
using replay_test::rangeTs;
using replay_test::replayDataRoot;
using replay_test::requireReplayData;
using replay_test::setArchiveEntry;
using replay_test::setDecodeMode;
using replay_test::setFast;
using replay_test::setFps;
using replay_test::setHostCacheLimit;
using replay_test::setLoop;
using replay_test::setMetadataFile;
using replay_test::setOutFrameType;
using replay_test::setPersistentUpload;
using replay_test::setReplayMetadataFile;
using replay_test::setReplayVideoFile;
using replay_test::setRunOnHost;
using replay_test::setSize;
using replay_test::setSource;
using replay_test::setStopPipelineAtEnd;
using replay_test::takeFrames;
using replay_test::takeTimedFrames;
using replay_test::TarKind;
using replay_test::writeMeta;

namespace {

std::vector<std::uint8_t> packedOf(const std::filesystem::path& path) {
    auto loaded = loadImg(path);
    REQUIRE(loaded != nullptr);
    const auto data = loaded->getData();
    return {data.begin(), data.end()};
}

void checkTs(const dai::ImgFrame& frame, std::int64_t sequence, std::int64_t tsMs) {
    CHECK(frame.getSequenceNum() == sequence);
    CHECK(timestampMs(frame.getTimestampDevice()) == tsMs);
    CHECK(frame.getTimestamp() == frame.getTimestampDevice());
}

void checkDefault(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames, const std::filesystem::path& source, int count, int width = 64, int height = 48) {
    REQUIRE(static_cast<int>(frames.size()) == count);
    for(int index = 0; index < count; ++index) {
        CHECK(frames[static_cast<std::size_t>(index)]->getWidth() == static_cast<unsigned>(width));
        CHECK(frames[static_cast<std::size_t>(index)]->getHeight() == static_cast<unsigned>(height));
        CHECK(frames[static_cast<std::size_t>(index)]->getType() == dai::ImgFrame::Type::NV12);
        checkTs(*frames[static_cast<std::size_t>(index)], index, static_cast<std::int64_t>(index) * 100);
        const auto packed = packedOf(source / ("cam_" + std::to_string(index) + ".dai"));
        CHECK(pixelsEqual(*frames[static_cast<std::size_t>(index)], packed, width, height, dai::ImgFrame::Type::NV12));
    }
}

void playDefault(HostReplay& fx) {
    fx.start();
    auto frames = takeFrames(fx.out, 3);
    checkDefault(frames, fx.source, 3);
    REQUIRE(fx.log.waitFor("Replay finished", std::chrono::seconds(10)));
    CHECK(fx.out->tryGet<dai::ImgFrame>() == nullptr);
}

std::filesystem::path videoOf(HostReplay& fx, const char* name) {
    requireReplayData();
    return copyFile(replayDataRoot() / name, fx.dir.path / name);
}

std::filesystem::path metaFile(
    const std::filesystem::path& dir, const char* name, int count, std::int64_t seq0, std::int64_t ts0, int width, int height, std::int64_t step) {
    const auto path = dir / name;
    writeMeta(path, count, seq0, ts0, width, height, step);
    return path;
}

void checkMeanY(const std::vector<std::shared_ptr<dai::ImgFrame>>& frames, double tolerance) {
    for(int index = 0; index < static_cast<int>(frames.size()); ++index) {
        CHECK(near(meanY(*frames[static_cast<std::size_t>(index)]), 16.0 + 7.0 * index, tolerance));
    }
}

void checkC3(const dai::ImgFrame& frame, int index) {
    checkTs(frame, 100 + index, 2000 + 100 * static_cast<std::int64_t>(index));
    const auto size = frame.transformation.getSize();
    CHECK(size.first == 1920);
    CHECK(size.second == 1080);
    const auto intrinsics = frame.transformation.getIntrinsicMatrix();
    CHECK(near(intrinsics[0][0], 960.0, 0.01));
    CHECK(near(intrinsics[1][1], 960.0, 0.01));
    CHECK(near(intrinsics[0][2], 960.0, 0.01));
    CHECK(near(intrinsics[1][2], 540.0, 0.01));
}

bool matrixIsIdentity(const std::array<std::array<float, 3>, 3>& matrix) {
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) {
            const float expected = row == col ? 1.f : 0.f;
            if(std::fabs(matrix[static_cast<std::size_t>(row)][static_cast<std::size_t>(col)] - expected) > 1e-3f) return false;
        }
    }
    return true;
}

bool bytesNear(const dai::ImgFrame& frame, int value, int tolerance) {
    const auto data = frame.getData();
    if(data.empty()) return false;
    for(auto byte : data) {
        if(std::abs(static_cast<int>(byte) - value) > tolerance) return false;
    }
    return true;
}

void checkUvNear(const dai::ImgFrame& frame, int value, int tolerance) {
    const int width = static_cast<int>(frame.getWidth());
    const int height = static_cast<int>(frame.getHeight());
    const int stride = std::max(static_cast<int>(frame.getStride()), width);
    const auto data = frame.getData();
    const int uv = frame.fb.p2Offset > 0 ? static_cast<int>(frame.fb.p2Offset) : stride * height;
    for(int row = 0; row < height / 2; ++row) {
        for(int col = 0; col < width; ++col) {
            const auto at = static_cast<std::size_t>(uv + row * stride + col);
            REQUIRE(at < data.size());
            CHECK(std::abs(static_cast<int>(data[at]) - value) <= tolerance);
        }
    }
}

std::filesystem::path customDir(HostReplay& fx,
                                int width,
                                int height,
                                const std::vector<std::int64_t>& sequences,
                                const std::vector<std::int64_t>& timestamps,
                                FrameFill fill = {},
                                const std::vector<std::string>& names = {}) {
    fx.source = fx.dir.path / "src";
    makeDaiDir(fx.source, width, height, sequences, timestamps, fill, names);
    setSource(*fx.node, fx.source);
    setFast(*fx.node);
    return fx.source;
}

}  // namespace

TEST_CASE("directory, archive, image, and generated video sources", "[replay][host]") {
    {  // A15 replay without setRunOnHost
        HostReplay fx;
        fx.frames(64, 48, 3);
        playDefault(fx);
        fx.pipeline.stop();
    }
    {  // A23 legacy setters replay the directory
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(3), rangeTs(3));
        fx.source = source;
        const auto meta = fx.dir.path / "x.mcap";
        writeMeta(meta, 3, 0, 0, 64, 48, 100);
        setReplayVideoFile(*fx.node, source);
        setReplayMetadataFile(*fx.node, meta);
        setFast(*fx.node);
        playDefault(fx);
        CHECK(fx.log.count(LineLevel::WARN, "x.mcap") == 1);
    }
    {  // B1 directory frames are ImgFrame
        HostReplay fx;
        fx.frames(64, 48, 3);
        fx.start();
        for(int index = 0; index < 3; ++index) {
            std::shared_ptr<dai::ADatatype> message = record_test::getFor<dai::ImgFrame>(*fx.out, std::chrono::seconds(10));
            auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(message);
            REQUIRE(frame != nullptr);
            CHECK(frame->getSequenceNum() == index);
        }
    }
    {  // B2 flat tar gives three frames
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(3), rangeTs(3));
        const auto archive = makeTar(fx.dir.path / "flat.tar", source, TarKind::FLAT);
        setSource(*fx.node, archive);
        setFast(*fx.node);
        fx.source = source;
        playDefault(fx);
    }
    {  // B3 gzip tar gives three frames
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(3), rangeTs(3));
        const auto archive = makeTar(fx.dir.path / "flat.tar.gz", source, TarKind::GZ);
        setSource(*fx.node, archive);
        setFast(*fx.node);
        fx.source = source;
        playDefault(fx);
    }
    {  // B52 S1 order timestamps and finished
        HostReplay fx;
        const auto source = makeS1(fx.dir.path / "s1");
        setSource(*fx.node, source);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 5);
        const std::int64_t sequences[] = {0, 1, 2, 5, 7};
        const std::int64_t times[] = {0, 100, 200, 500, 700};
        for(int index = 0; index < 5; ++index) {
            checkTs(*frames[static_cast<std::size_t>(index)], sequences[index], times[index]);
            const auto packed = packedOf(source / ("cam_" + std::to_string(sequences[index]) + ".dai"));
            CHECK(pixelsEqual(*frames[static_cast<std::size_t>(index)], packed, 64, 48, dai::ImgFrame::Type::NV12));
        }
        CHECK(fx.log.count(LineLevel::WARN, "cam.mcap") == 1);
        REQUIRE(fx.log.waitFor("Replay finished", std::chrono::seconds(10)));
        std::this_thread::sleep_for(std::chrono::seconds(1));
        CHECK(fx.pipeline.isRunning());
        CHECK(fx.out->tryGet<dai::ImgFrame>() == nullptr);
    }
    {  // B43 jpeg source is yuv420p near 98
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        std::filesystem::create_directories(source);
        copyFile(videoOf(fx, "gray100.jpg"), source / "img_0.jpg");
        setSource(*fx.node, source);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 1);
        CHECK(frames[0]->getType() == dai::ImgFrame::Type::YUV420p);
        CHECK(frames[0]->getWidth() == 64);
        CHECK(frames[0]->getHeight() == 48);
        CHECK(near(meanY(*frames[0]), 98.0, 2.0));
        checkUvNear(*frames[0], 128, 2);
    }
    {  // B44 png source mean Y is near 100
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        std::filesystem::create_directories(source);
        copyFile(videoOf(fx, "gray100.png"), source / "img_0.png");
        setSource(*fx.node, source);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 1);
        CHECK(frames[0]->getType() == dai::ImgFrame::Type::YUV420p);
        CHECK(near(meanY(*frames[0]), 100.0, 2.0));
    }
    {  // B49 h264 mean Y follows 16 plus 7n
        HostReplay fx;
        setSource(*fx.node, videoOf(fx, "plain_h264.mp4"));
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        checkMeanY(frames, 2.0);
    }
    {  // B50 ffv1 yuv420p mean Y is within 1 (video files decode through BGR on every build)
        HostReplay fx;
        setSource(*fx.node, videoOf(fx, "plain_ffv1.avi"));
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        checkMeanY(frames, 1.0);
    }
    {  // B51 mjpeg full-range Y 16 plus 7n becomes limited-range Y
        HostReplay fx;
        setSource(*fx.node, videoOf(fx, "plain_mjpeg.mp4"));
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        for(int index = 0; index < 30; ++index) {
            const double fullRange = 16.0 + 7.0 * index;
            CHECK(near(meanY(*frames[static_cast<std::size_t>(index)]), 16.0 + fullRange * 219.0 / 255.0, 2.0));
        }
    }
}

namespace {

// Keep in sync with bgr_pattern() in tests/scripts/make_replay_test_data.py.
std::vector<std::uint8_t> bgrPattern(int width, int height, int n) {
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
    for(int y = 0; y < height; ++y) {
        for(int x = 0; x < width; ++x) {
            auto* pixel = bytes.data() + (static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)) * 3;
            pixel[0] = static_cast<std::uint8_t>((x * 4 + n) & 255);
            pixel[1] = static_cast<std::uint8_t>((y * 5 + 2 * n) & 255);
            pixel[2] = static_cast<std::uint8_t>(((x + y) * 3 + 200 - 3 * n) & 255);
        }
    }
    return bytes;
}

std::shared_ptr<dai::ImgFrame> bgrFrame(int width, int height, int n) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(dai::ImgFrame::Type::BGR888i);
    frame->setWidth(static_cast<unsigned>(width));
    frame->setHeight(static_cast<unsigned>(height));
    frame->setData(bgrPattern(width, height, n));
    frame->setSequenceNum(n);
    const auto when = record_test::steadyAtMs(static_cast<std::int64_t>(n) * 100);
    frame->setTimestamp(when);
    frame->setTimestampDevice(when);
    frame->sourceFb = frame->fb;
    frame->transformation = dai::ImgTransformation(static_cast<std::size_t>(width), static_cast<std::size_t>(height), record_test::intrinsicsT(width, height));
    return frame;
}

std::shared_ptr<dai::EncodedFrame> grayJpegFrame(int n, std::uint8_t value) {
    const cv::Mat gray(48, 64, CV_8UC1, cv::Scalar(value));
    std::vector<std::uint8_t> jpeg;
    REQUIRE(cv::imencode(".jpg", gray, jpeg));
    return record_test::makeEncoded(n, dai::EncodedFrame::Profile::JPEG, std::move(jpeg));
}

// Records the frames with a host RecordVideo in VIDEO format and returns the recording directory.
std::filesystem::path recordVideo(record_test::HostRecord& rec, const std::vector<std::shared_ptr<dai::ADatatype>>& frames) {
    record_test::setFormat(*rec.node, record_test::Format::VIDEO);
    record_test::setFps(*rec.node, 30u);
    rec.pipeline.start();
    for(std::size_t n = 0; n < frames.size(); ++n) {
        record_test::sendFrame(rec.frames, frames[n]);
        REQUIRE(rec.log.waitFor("Record wrote frame " + std::to_string(n), std::chrono::seconds(10)));
    }
    auto stopped = record_test::stopAndStatus(rec.pipeline, rec.status, *rec.node);
    REQUIRE(stopped != nullptr);
    CHECK(stopped->state == dai::RecordStatus::State::STOPPED);
    CHECK(stopped->frameCount == static_cast<std::int32_t>(frames.size()));
    return rec.recDir();
}

}  // namespace

TEST_CASE("B53 raw RecordVideo video (FFV1 .avi) replays the recorded BGR pixels exactly", "[replay][host]") {
    {
        record_test::HostRecord rec;
        std::vector<std::shared_ptr<dai::ADatatype>> sent;
        for(int n = 0; n < 5; ++n) sent.push_back(bgrFrame(64, 48, n));
        const auto recording = recordVideo(rec, sent);
        REQUIRE(std::filesystem::exists(recording / "cam.avi"));

        HostReplay fx;
        setSource(*fx.node, recording / "cam.avi");
        setMetadataFile(*fx.node, recording / "cam.mcap");
        setOutFrameType(*fx.node, dai::ImgFrame::Type::BGR888i);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 5);
        for(int n = 0; n < 5; ++n) {
            const auto& frame = *frames[static_cast<std::size_t>(n)];
            CHECK(frame.getSequenceNum() == n);
            CHECK(frame.getType() == dai::ImgFrame::Type::BGR888i);
            CHECK(pixelsEqual(frame, bgrPattern(64, 48, n), 64, 48, dai::ImgFrame::Type::BGR888i));
        }
        REQUIRE(fx.log.waitFor("Replay finished", std::chrono::seconds(10)));
    }
}

TEST_CASE("B54 gray MJPEG RecordVideo video (.mp4) replays the recorded gray levels", "[replay][host]") {
    {
        record_test::HostRecord rec;
        const std::uint8_t levels[] = {20, 60, 128, 200, 235};
        std::vector<std::shared_ptr<dai::ADatatype>> sent;
        for(int n = 0; n < 5; ++n) sent.push_back(grayJpegFrame(n, levels[n]));
        const auto recording = recordVideo(rec, sent);
        REQUIRE(std::filesystem::exists(recording / "cam.mp4"));

        HostReplay fx;
        setSource(*fx.node, recording / "cam.mp4");
        setMetadataFile(*fx.node, recording / "cam.mcap");
        setOutFrameType(*fx.node, dai::ImgFrame::Type::GRAY8);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 5);
        for(int n = 0; n < 5; ++n) {
            const auto& frame = *frames[static_cast<std::size_t>(n)];
            CHECK(frame.getSequenceNum() == n);
            CHECK(frame.getType() == dai::ImgFrame::Type::GRAY8);
            CHECK(bytesNear(frame, levels[n], 1));
        }
        REQUIRE(fx.log.waitFor("Replay finished", std::chrono::seconds(10)));
    }
}

TEST_CASE("B55 develop raw recordings (FFV1 BGRA .avi and .mkv + .mcap) replay exactly", "[replay][host]") {
    for(const char* name : {"develop_raw.avi", "develop_raw.mkv"}) {
        INFO(name);
        HostReplay fx;
        requireReplayData();
        const auto video = copyFile(replayDataRoot() / name, fx.dir.path / ("cam" + std::filesystem::path(name).extension().string()));
        const auto meta = metaFile(fx.dir.path, "cam.mcap", 10, 9, 1000, 64, 48, 33);
        setSource(*fx.node, video);
        setMetadataFile(*fx.node, meta);
        setOutFrameType(*fx.node, dai::ImgFrame::Type::BGR888i);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 10);
        for(int n = 0; n < 10; ++n) {
            const auto& frame = *frames[static_cast<std::size_t>(n)];
            CHECK(frame.getSequenceNum() == 9 + n);
            CHECK(pixelsEqual(frame, bgrPattern(64, 48, n), 64, 48, dai::ImgFrame::Type::BGR888i));
        }
        REQUIRE(fx.log.waitFor("Replay finished", std::chrono::seconds(10)));
    }
}

TEST_CASE("metadata, loop timestamps, output type, and resize", "[replay][host]") {
    {  // A9 size 2x2 yields three frames
        HostReplay fx;
        fx.frames(64, 48, 3);
        setSize(*fx.node, 2, 2);
        fx.start();
        auto frames = takeFrames(fx.out, 3);
        for(int index = 0; index < 3; ++index) {
            CHECK(frames[static_cast<std::size_t>(index)]->getSequenceNum() == index);
            CHECK(frames[static_cast<std::size_t>(index)]->getWidth() == 2);
            CHECK(frames[static_cast<std::size_t>(index)]->getHeight() == 2);
            CHECK(frames[static_cast<std::size_t>(index)]->getType() == dai::ImgFrame::Type::NV12);
        }
    }
    {  // C15 loop extrapolates recorded intervals
        // The listed tuples use the recorded mean interval. setFps(1000) would replace that interval, so fps stays unset.
        HostReplay fx;
        customDir(fx, 64, 48, {10, 11, 12}, {1000, 1100, 1300});
        setLoop(*fx.node, true);
        setFps(*fx.node, 0.f);
        fx.start();
        auto frames = takeFrames(fx.out, 7);
        const std::pair<std::int64_t, std::int64_t> expected[] = {{10, 1000}, {11, 1100}, {12, 1300}, {13, 1450}, {14, 1550}, {15, 1750}, {16, 1900}};
        for(int index = 0; index < 7; ++index) checkTs(*frames[static_cast<std::size_t>(index)], expected[index].first, expected[index].second);
    }
    {  // C23 resize updates the transformation
        HostReplay fx;
        customDir(fx, 640, 480, rangeSeq(2), rangeTs(2));
        setSize(*fx.node, 320, 240);
        fx.start();
        auto frames = takeFrames(fx.out, 2);
        for(const auto& frame : frames) {
            CHECK(frame->getWidth() == 320);
            CHECK(frame->getHeight() == 240);
            const auto size = frame->transformation.getSize();
            CHECK(size.first == 320);
            CHECK(size.second == 240);
            const auto intrinsics = frame->transformation.getIntrinsicMatrix();
            CHECK(near(intrinsics[0][0], 160.0, 0.01));
            CHECK(near(intrinsics[1][1], 160.0, 0.01));
            CHECK(near(intrinsics[0][2], 160.0, 0.01));
            CHECK(near(intrinsics[1][2], 120.0, 0.01));
        }
    }
    {  // D2 gray output is the luma plane
        HostReplay fx;
        customDir(fx, 64, 48, {0}, {0}, FrameFill::plainYuv(100, 128, 128));
        setOutFrameType(*fx.node, dai::ImgFrame::Type::GRAY8);
        fx.start();
        auto frame = takeFrames(fx.out, 1).front();
        CHECK(frame->getType() == dai::ImgFrame::Type::GRAY8);
        CHECK(bytesNear(*frame, 100, 0));
    }
    {  // D8 raw16 stays raw16
        HostReplay fx;
        const auto source = fx.dir.path / "src";
        std::filesystem::create_directories(source);
        const auto first = makeDaiFrame(source / "cam_0.dai", 64, 48, 0, 0, dai::ImgFrame::Type::RAW16, FrameFill::plainByte(40));
        const auto second = makeDaiFrame(source / "cam_1.dai", 64, 48, 1, 100, dai::ImgFrame::Type::RAW16, FrameFill::plainByte(40));
        setSource(*fx.node, source);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 2);
        CHECK(frames[0]->getType() == dai::ImgFrame::Type::RAW16);
        CHECK(frames[1]->getType() == dai::ImgFrame::Type::RAW16);
        CHECK(pixelsEqual(*frames[0], first, 64, 48, dai::ImgFrame::Type::RAW16));
        CHECK(pixelsEqual(*frames[1], second, 64, 48, dai::ImgFrame::Type::RAW16));
    }
    {  // D13 half size keeps plain yuv within 1
        HostReplay fx;
        customDir(fx, 640, 480, rangeSeq(2), rangeTs(2), FrameFill::plainYuv(90, 100, 160));
        setSize(*fx.node, 320, 240);
        fx.start();
        auto frames = takeFrames(fx.out, 2);
        for(const auto& frame : frames) {
            CHECK(frame->getWidth() == 320);
            CHECK(frame->getHeight() == 240);
            CHECK(near(meanY(*frame), 90.0, 1.0));
        }
    }
    {  // C3 metadata overrides h264 timestamps
        HostReplay fx;
        setSource(*fx.node, videoOf(fx, "plain_h264.mp4"));
        setMetadataFile(*fx.node, metaFile(fx.dir.path, "meta30.mcap", 30, 100, 2000, 1920, 1080, 100));
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        for(int index = 0; index < 30; ++index) checkC3(*frames[static_cast<std::size_t>(index)], index);
    }
    {  // C5 metadata one long plays the first frames
        HostReplay fx;
        const auto meta = fx.dir.path / "meta31.mcap";
        std::vector<record_test::McapEntry> entries;
        for(int index = 0; index < 30; ++index) entries.push_back({100 + index, 2000 + 100 * index, 1920, 1080});
        entries.push_back({130, 5000, 1920, 1080});
        record_test::makeMcap(meta, entries);
        setSource(*fx.node, videoOf(fx, "plain_h264.mp4"));
        setMetadataFile(*fx.node, meta);
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        for(int index = 0; index < 30; ++index) checkC3(*frames[static_cast<std::size_t>(index)], index);
    }
    {  // C12 video without metadata uses defaults
        HostReplay fx;
        setSource(*fx.node, videoOf(fx, "plain_h264.mp4"));
        setFast(*fx.node);
        fx.start();
        auto frames = takeFrames(fx.out, 30);
        REQUIRE(frames.size() == 30);
        std::int64_t previous = -1;
        for(int index = 0; index < 30; ++index) {
            const auto& frame = *frames[static_cast<std::size_t>(index)];
            CHECK(frame.getType() == dai::ImgFrame::Type::YUV420p);
            CHECK(frame.getSequenceNum() == index);
            const auto ts = timestampMs(frame.getTimestampDevice());
            CHECK(ts > previous);
            previous = ts;
            const auto size = frame.transformation.getSize();
            CHECK(size.first == 1920);
            CHECK(size.second == 1080);
            CHECK(matrixIsIdentity(frame.transformation.getTransformationMatrix()));
            CHECK(matrixIsIdentity(frame.transformation.getIntrinsicMatrix()));
            CHECK(frame.sourceFb.width == frame.fb.width);
            CHECK(frame.sourceFb.height == frame.fb.height);
            CHECK(frame.sourceFb.stride == frame.fb.stride);
            CHECK(frame.sourceFb.type == frame.fb.type);
            CHECK_FALSE(frame.getTimestampSystem().has_value());
        }
    }
    {  // D18 predecode matches stream pixels
        HostReplay fx;
        const auto video = videoOf(fx, "plain_h264.mp4");
        setSource(*fx.node, video);
        setFast(*fx.node);
        fx.start();
        auto streamed = takeFrames(fx.out, 30);
        fx.pipeline.stop();
        fx.pipeline.wait();
        HostReplay pre;
        setSource(*pre.node, video);
        setFast(*pre.node);
        setDecodeMode(*pre.node, DecodeMode::PRE_DECODE);
        pre.start();
        auto decoded = takeFrames(pre.out, 30);
        REQUIRE(decoded.size() == streamed.size());
        for(std::size_t index = 0; index < decoded.size(); ++index) {
            CHECK(replay_test::pixelsWithin(*decoded[index], *streamed[index], 0));
        }
    }
}

TEST_CASE("pacing, isRunning, and stop-at-end", "[replay][host]") {
    {  // E1 ten frames at 10 fps
        HostReplay fx;
        fx.frames(64, 48, 10);
        setFps(*fx.node, 10.f);
        fx.start();
        const auto taken = takeTimedFrames(fx.out, 10);
        std::vector<double> nominal(10);
        for(int index = 0; index < 10; ++index) nominal[static_cast<std::size_t>(index)] = 100.0 * index;
        checkNodeGaps(taken.frames, nominal);
        checkArrivals(taken.arrivals, nominal);
    }
    {  // E2 queue of one catches up after a hold
        HostReplay fx;
        fx.frames(64, 48, 10);
        setFps(*fx.node, 10.f);
        fx.queueOf(1, true);
        fx.start();
        std::vector<std::chrono::steady_clock::time_point> arrivals;
        std::vector<std::int64_t> sequences;
        for(int index = 0; index < 10; ++index) {
            if(index == 4) std::this_thread::sleep_for(std::chrono::milliseconds(350));
            auto frame = record_test::getFor<dai::ImgFrame>(*fx.out, std::chrono::seconds(10));
            REQUIRE(frame != nullptr);
            arrivals.push_back(std::chrono::steady_clock::now());
            sequences.push_back(frame->getSequenceNum());
        }
        for(int index = 0; index < 10; ++index) CHECK(sequences[static_cast<std::size_t>(index)] == index);
        const auto gap = [](const std::chrono::steady_clock::time_point& left, const std::chrono::steady_clock::time_point& right) {
            return std::chrono::duration<double, std::milli>(right - left).count();
        };
        CHECK(gap(arrivals[4], arrivals[5]) < 50.0);
        CHECK(gap(arrivals[5], arrivals[6]) < 50.0);
        CHECK(gap(arrivals[7], arrivals[8]) >= 90.0);
        CHECK(gap(arrivals[8], arrivals[9]) >= 90.0);
    }
    {  // ReplayVideo isRunning is true from start until stop
        HostReplay fx;
        fx.frames(64, 48, 3);
        CHECK_FALSE(fx.node->isRunning());
        fx.start();
        CHECK(fx.node->isRunning());
        CHECK(takeFrames(fx.out, 3).size() == 3);
        CHECK(fx.node->isRunning());
        fx.pipeline.stop();
        fx.pipeline.wait();
        CHECK_FALSE(fx.node->isRunning());
    }
    {  // E11 stop at end stops the pipeline
        HostReplay fx;
        fx.frames(64, 48, 3);
        setStopPipelineAtEnd(*fx.node, true);
        fx.start();
        CHECK(takeFrames(fx.out, 3).size() == 3);
        CHECK(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, std::chrono::seconds(10)));
        fx.pipeline.wait();
    }
    {  // E12 the last finished node stops the pipeline
        HostReplay fx;
        fx.frames(64, 48, 3);
        setStopPipelineAtEnd(*fx.node, true);
        auto slow = fx.pipeline.create<dai::node::ReplayVideo>();
        record_test::watchNode(*slow);
        const auto source = fx.dir.path / "slow";
        makeDaiDir(source, 64, 48, rangeSeq(30), rangeTs(30));
        setSource(*slow, source);
        setLoop(*slow, false);
        setFps(*slow, 10.f);
        setStopPipelineAtEnd(*slow, true);
        slow->out.createOutputQueue(4, false);
        fx.start();
        auto frames = takeFrames(fx.out, 3);
        REQUIRE(frames.size() == 3);
        CHECK(fx.pipeline.isRunning());
        std::this_thread::sleep_for(std::chrono::seconds(2));
        CHECK(fx.pipeline.isRunning());
        CHECK(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, std::chrono::seconds(15)));
    }
}

TEST_CASE("stop at end stops at once and loses no frame", "[replay][host]") {
    {  // E11b the pipeline stops right after the last frame; RecordVideo has every frame when stop() returns
        HostReplay fx;
        fx.frames(64, 48, 30);
        setStopPipelineAtEnd(*fx.node, true);
        auto record = fx.pipeline.create<dai::node::RecordVideo>();
        record_test::setFormat(*record, record_test::Format::RAW_FRAMES);
        record_test::setOutputDirectory(*record, fx.dir.path / "out");
        record_test::setRecordingName(*record, "rec");
        record_test::setStreamName(*record, "cam");
        record->input.setBlocking(true);
        fx.node->out.link(record->input);
        fx.start();
        REQUIRE(takeFrames(fx.out, 30).size() == 30);
        const auto lastFrame = std::chrono::steady_clock::now();
        REQUIRE(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, std::chrono::seconds(10)));
        CHECK(std::chrono::steady_clock::now() - lastFrame < std::chrono::seconds(2));
        const auto status = record_test::getStatus(*record);
        REQUIRE(status != nullptr);
        CHECK(status->state == dai::RecordStatus::State::STOPPED);
        CHECK(status->frameCount == 30);
        fx.pipeline.wait();
        CHECK(record_test::fileCount(fx.dir.path / "out" / "rec" / "cam") == 30);
    }
    {  // E15 a stream that ends with an exception leaves the stop count: the other stream still stops the pipeline
        HostReplay fx;
        fx.frames(64, 48, 30);
        setStopPipelineAtEnd(*fx.node, true);
        setFps(*fx.node, 10.f);
        auto other = fx.pipeline.create<dai::node::ReplayVideo>();
        record_test::watchNode(*other);
        const auto source = fx.dir.path / "other";
        makeDaiDir(source, 64, 48, rangeSeq(10), rangeTs(10));
        setSource(*other, source);
        setLoop(*other, false);
        setFps(*other, 10.f);
        setStopPipelineAtEnd(*other, true);
        other->out.createOutputQueue(16, false);
        fx.start();
        REQUIRE(takeFrames(fx.out, 2).size() == 2);
        fx.out->close();  // The next send of the first stream throws
        CHECK(record_test::waitUntil([&] { return !fx.pipeline.isRunning(); }, std::chrono::seconds(10)));
        fx.pipeline.wait();
    }
}

TEST_CASE("host predecode cache is reused and kept after stop", "[replay][host]") {
    {  // G1 persistent predecode keeps one decoded entry
        HostReplay fx;
        HostCacheGuard guard(&fx.pipeline);
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(100), rangeTs(100));
        setSource(*fx.node, source);
        setFast(*fx.node);
        setDecodeMode(*fx.node, DecodeMode::PRE_DECODE);
        setPersistentUpload(*fx.node, true);
        fx.start();
        REQUIRE(fx.log.waitFor("100/100", std::chrono::seconds(60)));
        CHECK(fx.log.count(LineLevel::INFO, "Replay decode") == 10);
        fx.pipeline.stop();
        const auto info = getHostCacheInfo();
        REQUIRE(info.entries.size() == 2);
        bool sawSource = false;
        bool sawDecoded = false;
        for(const auto& entry : info.entries) {
            CHECK(entry.sourceHash == hashDir(source));
            CHECK_FALSE(entry.inUse);
            if(entry.kind == CacheKind::SOURCE) sawSource = true;
            if(entry.kind == CacheKind::DECODED) sawDecoded = true;
        }
        CHECK(sawSource);
        CHECK(sawDecoded);
    }
    {  // G2 second run reuses the decoded entry
        HostReplay fx;
        HostCacheGuard guard(&fx.pipeline);
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(100), rangeTs(100));
        setSource(*fx.node, source);
        setFast(*fx.node);
        setDecodeMode(*fx.node, DecodeMode::PRE_DECODE);
        setPersistentUpload(*fx.node, true);
        fx.start();
        REQUIRE(fx.log.waitFor("100/100", std::chrono::seconds(60)));
        fx.pipeline.stop();
        fx.pipeline.wait();
        const int before = fx.log.countSubstring("Replay decode");
        const int finished = fx.log.countSubstring("Replay finished");
        dai::Pipeline second{false};
        auto node = second.create<dai::node::ReplayVideo>();
        record_test::watchNode(*node);
        setSource(*node, source);
        setFast(*node);
        setDecodeMode(*node, DecodeMode::PRE_DECODE);
        setPersistentUpload(*node, true);
        auto out = node->out.createOutputQueue(16, true);
        second.start();
        // Nobody else reads. A blocking queue of 16 cannot hold the 100 frames, so drain it or the node never finishes.
        REQUIRE(record_test::waitUntil(
            [&] {
                while(out->tryGet<dai::ImgFrame>() != nullptr) {
                }
                return fx.log.countSubstring("Replay finished") > finished;
            },
            std::chrono::seconds(30)));
        second.stop();
        CHECK(fx.log.countSubstring("Replay decode") == before);
        CHECK(getHostCacheInfo().entries.size() == 2);
    }
    {  // G7 default upload keeps the entry at stop
        HostReplay fx;
        HostCacheGuard guard(&fx.pipeline);
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(100), rangeTs(100));
        setSource(*fx.node, source);
        setFast(*fx.node);
        setDecodeMode(*fx.node, DecodeMode::PRE_DECODE);
        fx.start();
        REQUIRE(takeFrames(fx.out, 1).size() == 1);
        const auto during = getHostCacheInfo();
        REQUIRE(during.entries.size() == 2);
        for(const auto& entry : during.entries) CHECK(entry.inUse);
        fx.pipeline.stop();
        const auto after = getHostCacheInfo();
        REQUIRE(after.entries.size() == 2);
        bool sawSource = false;
        bool sawDecoded = false;
        for(const auto& entry : after.entries) {
            CHECK_FALSE(entry.inUse);
            if(entry.kind == CacheKind::SOURCE) sawSource = true;
            if(entry.kind == CacheKind::DECODED) sawDecoded = true;
        }
        CHECK(sawSource);
        CHECK(sawDecoded);
    }
    {  // G6 clear after stop removes the entries while the pipeline object still exists
        HostReplay fx;
        HostCacheGuard guard(&fx.pipeline);
        const auto source = fx.dir.path / "src";
        makeDaiDir(source, 64, 48, rangeSeq(100), rangeTs(100));
        setSource(*fx.node, source);
        setFast(*fx.node);
        setDecodeMode(*fx.node, DecodeMode::PRE_DECODE);
        setPersistentUpload(*fx.node, true);
        fx.start();
        REQUIRE(fx.log.waitFor("100/100", std::chrono::seconds(60)));
        fx.pipeline.stop();
        REQUIRE_FALSE(getHostCacheInfo().entries.empty());
        clearHostCache();
        CHECK(getHostCacheInfo().entries.empty());
    }
    {  // G8 a stopped host replay starts again and plays from its cache
        HostReplay fx;
        HostCacheGuard guard(&fx.pipeline);
        fx.frames(64, 48, 3);
        setLoop(*fx.node, false);
        setStopPipelineAtEnd(*fx.node, false);
        setDecodeMode(*fx.node, DecodeMode::PRE_DECODE);
        setPersistentUpload(*fx.node, false);
        fx.pipeline.start();
        REQUIRE(record_test::waitUntil([&] { return fx.log.countSubstring("Replay finished") >= 1; }, std::chrono::seconds(30)));
        fx.pipeline.stop();
        fx.pipeline.wait();
        CHECK(getHostCacheInfo().entries.empty());
        fx.pipeline.start();
        REQUIRE(record_test::waitUntil([&] { return fx.log.countSubstring("Replay finished") >= 2; }, std::chrono::seconds(30)));
        const auto during = getHostCacheInfo();
        CHECK(during.entries.size() == 2);
        for(const auto& entry : during.entries) CHECK(entry.inUse);
        fx.pipeline.stop();
        fx.pipeline.wait();
        CHECK(getHostCacheInfo().entries.empty());
    }
}
