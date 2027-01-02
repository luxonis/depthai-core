#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "../../../helpers/replay_test_support.hpp"

TEST_CASE("data replay helpers", "[replay][data]") {
    replay_test::TempDir dir;
    std::ofstream(dir.path / "a", std::ios::binary) << "1";
    std::ofstream(dir.path / "b", std::ios::binary) << "2";
    CHECK(dai::replay::sha1OfDirectory(dir.path) == "35b4a27e9529a132ff848b9376d06604e980ba5a");
    std::ofstream(dir.path / "abc.txt", std::ios::binary) << "abc";
    CHECK(dai::replay::sha1OfFile(dir.path / "abc.txt") == "a9993e364706816aba3e25717850c26c9cd0d89d");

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

using replay_test::copyFile;
using replay_test::HostReplay;
using replay_test::pixelsEqual;
using replay_test::replayDataRoot;
using replay_test::requireReplayData;
using replay_test::setFast;
using replay_test::setMetadataFile;
using replay_test::setOutFrameType;
using replay_test::setSource;
using replay_test::takeFrames;
using replay_test::writeMeta;

namespace {

std::filesystem::path metaFile(
    const std::filesystem::path& dir, const char* name, int count, std::int64_t seq0, std::int64_t ts0, int width, int height, std::int64_t step) {
    const auto path = dir / name;
    writeMeta(path, count, seq0, ts0, width, height, step);
    return path;
}

}  // namespace

namespace {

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

}  // namespace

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
