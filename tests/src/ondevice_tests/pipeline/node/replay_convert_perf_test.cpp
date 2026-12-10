// Device timings for ReplayVideo resize, chroma packing, and color conversion.
// Each line starts with PERF. The first received frame waits for the source upload.
// Set DEPTHAI_REPLAY_PERF_VIDEO to an H.264 .mp4 to time the decoder path as well.

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "../../../helpers/replay_test_support.hpp"

using replay_test::DeviceReplay;
using replay_test::meanY;
using replay_test::setFps;
using replay_test::setLoop;
using replay_test::setOutFrameType;
using replay_test::setSize;
using replay_test::setSource;
using replay_test::setStopPipelineAtEnd;

namespace {

using Type = dai::ImgFrame::Type;

std::vector<std::uint8_t> yuvBytes(int width, int height, bool nv12, bool gradient, std::uint8_t yValue, std::uint8_t uValue, std::uint8_t vValue) {
    const std::size_t ySize = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    const std::size_t chroma = ySize / 4;
    std::vector<std::uint8_t> data(ySize + 2 * chroma);
    for(std::size_t index = 0; index < ySize; ++index) data[index] = gradient ? static_cast<std::uint8_t>(index) : yValue;
    for(std::size_t index = 0; index < chroma; ++index) {
        const auto u = gradient ? static_cast<std::uint8_t>(index * 3) : uValue;
        const auto v = gradient ? static_cast<std::uint8_t>(index * 5) : vValue;
        if(nv12) {
            data[ySize + 2 * index] = u;
            data[ySize + 2 * index + 1] = v;
        } else {
            data[ySize + index] = u;
            data[ySize + chroma + index] = v;
        }
    }
    return data;
}

std::vector<std::uint8_t> bgrBytes(int width, int height, bool gradient, std::uint8_t blue, std::uint8_t green, std::uint8_t red) {
    std::vector<std::uint8_t> data(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
    for(std::size_t index = 0; index < data.size(); index += 3) {
        data[index] = gradient ? static_cast<std::uint8_t>(index) : blue;
        data[index + 1] = gradient ? static_cast<std::uint8_t>(index + 1) : green;
        data[index + 2] = gradient ? static_cast<std::uint8_t>(index + 2) : red;
    }
    return data;
}

void saveFrame(const std::filesystem::path& path, Type type, int width, int height, std::int64_t sequence, std::vector<std::uint8_t> bytes) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(static_cast<unsigned>(width), static_cast<unsigned>(height));
    frame->setData(std::move(bytes));
    frame->setSequenceNum(sequence);
    const auto when = record_test::steadyAtMs(0);
    frame->setTimestamp(when);
    frame->setTimestampDevice(when);
    frame->transformation =
        dai::ImgTransformation(static_cast<std::size_t>(width), static_cast<std::size_t>(height), record_test::intrinsicsT(width, height));
    frame->save(path);
}

std::filesystem::path writeDir(const std::filesystem::path& dir, Type type, int width, int height, int count, const std::vector<std::uint8_t>& bytes) {
    std::filesystem::create_directories(dir);
    for(int index = 0; index < count; ++index) saveFrame(dir / ("cam_" + std::to_string(index) + ".dai"), type, width, height, index, bytes);
    return dir;
}

struct Played {
    double seconds = 0;
    std::shared_ptr<dai::ImgFrame> frame;
};

Played play(DeviceReplay& fx, const std::filesystem::path& source, Type type, int outW, int outH, int warmup, int frames) {
    auto& pipeline = fx.begin();
    auto replay = pipeline.create<dai::node::ReplayVideo>();
    record_test::watchNode(*replay);
    setSource(*replay, source);
    setLoop(*replay, true);
    setStopPipelineAtEnd(*replay, false);
    setFps(*replay, 1000000.f);
    setOutFrameType(*replay, type);
    if(outW > 0) setSize(*replay, outW, outH);
    auto queue = replay->out.createOutputQueue(4, true);
    pipeline.start();
    std::shared_ptr<dai::ImgFrame> frame;
    for(int index = 0; index < warmup; ++index) {
        frame = record_test::getFor<dai::ImgFrame>(*queue, std::chrono::seconds(index == 0 ? 180 : 30));
        REQUIRE(frame != nullptr);
    }
    const auto start = std::chrono::steady_clock::now();
    for(int index = 0; index < frames; ++index) {
        frame = record_test::getFor<dai::ImgFrame>(*queue, std::chrono::seconds(30));
        REQUIRE(frame != nullptr);
    }
    const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    fx.stop();
    return {seconds, frame};
}

void report(const std::string& name, int frames, double seconds) {
    const double fps = seconds > 0 ? static_cast<double>(frames) / seconds : 0;
    const double ms = frames > 0 ? seconds * 1000.0 / static_cast<double>(frames) : 0;
    std::cout << "PERF " << name << " frames=" << frames << " seconds=" << seconds << " fps=" << fps << " ms=" << ms << std::endl;
}

void requireSize(const dai::ImgFrame& frame, Type type, int width, int height) {
    REQUIRE(frame.getType() == type);
    REQUIRE(frame.getWidth() == static_cast<unsigned>(width));
    REQUIRE(frame.getHeight() == static_cast<unsigned>(height));
}

void requirePlane(const dai::ImgFrame& frame, std::size_t offset, std::size_t count, std::uint8_t value) {
    const auto data = frame.getData();
    REQUIRE(offset + count <= data.size());
    bool same = true;
    for(std::size_t index = 0; index < count; ++index) {
        if(data[offset + index] != value) {
            same = false;
            break;
        }
    }
    REQUIRE(same);
}

std::filesystem::path perfVideo() {
    if(const char* env = std::getenv("DEPTHAI_REPLAY_PERF_VIDEO")) {
        const std::filesystem::path path(env);
        if(std::filesystem::is_regular_file(path)) return path;
    }
#ifdef REPLAY_PERF_VIDEOS
    const auto built = std::filesystem::path(REPLAY_PERF_VIDEOS) / "perf3840x2160at30" / "frames.mp4";
    if(std::filesystem::is_regular_file(built)) return built;
#endif
    return {};
}

}  // namespace

TEST_CASE("Device chroma pack keeps the planes", "[replay][perf][device]") {
    DeviceReplay fx;
    const int width = 64;
    const int height = 48;
    const std::size_t ySize = static_cast<std::size_t>(width) * height;
    const std::size_t chroma = ySize / 4;
    const auto yuvDir = writeDir(fx.dir.path / "yuv", Type::YUV420p, width, height, 2, yuvBytes(width, height, false, false, 100, 128, 160));
    const auto nvDir = writeDir(fx.dir.path / "nv", Type::NV12, width, height, 2, yuvBytes(width, height, true, false, 100, 128, 160));

    const auto toNv = play(fx, yuvDir, Type::NV12, 0, 0, 1, 1);
    requireSize(*toNv.frame, Type::NV12, width, height);
    requirePlane(*toNv.frame, 0, ySize, 100);
    const auto nvData = toNv.frame->getData();
    bool packed = true;
    for(std::size_t index = 0; index < chroma; ++index) {
        if(nvData[ySize + 2 * index] != 128 || nvData[ySize + 2 * index + 1] != 160) packed = false;
    }
    REQUIRE(packed);

    const auto toYuv = play(fx, nvDir, Type::YUV420p, 0, 0, 1, 1);
    requireSize(*toYuv.frame, Type::YUV420p, width, height);
    requirePlane(*toYuv.frame, 0, ySize, 100);
    requirePlane(*toYuv.frame, ySize, chroma, 128);
    requirePlane(*toYuv.frame, ySize + chroma, chroma, 160);

    const auto toBgr = play(fx, nvDir, Type::BGR888i, 0, 0, 1, 1);
    requireSize(*toBgr.frame, Type::BGR888i, width, height);
    requirePlane(*toBgr.frame, 0, static_cast<std::size_t>(width) * height * 3, 100);
}

TEST_CASE("Device resize keeps a constant plane", "[replay][perf][device]") {
    DeviceReplay fx;
    const auto source = writeDir(fx.dir.path / "nv", Type::NV12, 64, 48, 2, yuvBytes(64, 48, true, false, 90, 110, 140));
    const auto played = play(fx, source, Type::NV12, 32, 24, 1, 1);
    requireSize(*played.frame, Type::NV12, 32, 24);
    CHECK(std::fabs(meanY(*played.frame) - 90.0) <= 1.0);
    const auto data = played.frame->getData();
    const std::size_t ySize = 32 * 24;
    REQUIRE(data.size() >= ySize + ySize / 2);
    bool chromaNear = true;
    for(std::size_t index = ySize; index < data.size(); index += 2) {
        if(std::abs(static_cast<int>(data[index]) - 110) > 1 || std::abs(static_cast<int>(data[index + 1]) - 140) > 1) chromaNear = false;
    }
    CHECK(chromaNear);
}

TEST_CASE("Device BGR to NV12 is uniform", "[replay][perf][device]") {
    DeviceReplay fx;
    const auto source = writeDir(fx.dir.path / "bgr", Type::BGR888i, 64, 48, 2, bgrBytes(64, 48, false, 10, 20, 30));
    const auto played = play(fx, source, Type::NV12, 0, 0, 1, 1);
    requireSize(*played.frame, Type::NV12, 64, 48);
    const auto data = played.frame->getData();
    const std::size_t ySize = 64 * 48;
    REQUIRE(data.size() >= ySize + ySize / 2);
    bool uniform = data[0] != 0;
    for(std::size_t index = 1; index < ySize && uniform; ++index) uniform = data[index] == data[0];
    for(std::size_t index = ySize + 2; index < data.size() && uniform; index += 2) {
        uniform = data[index] == data[ySize] && data[index + 1] == data[ySize + 1];
    }
    REQUIRE(uniform);
}

TEST_CASE("Device conversion rate", "[replay][perf][device]") {
    DeviceReplay fx;
    const auto nvHd = writeDir(fx.dir.path / "nv1080", Type::NV12, 1920, 1080, 4, yuvBytes(1920, 1080, true, true, 0, 0, 0));
    const auto yuvHd = writeDir(fx.dir.path / "yuv1080", Type::YUV420p, 1920, 1080, 4, yuvBytes(1920, 1080, false, true, 0, 0, 0));
    const auto bgrHd = writeDir(fx.dir.path / "bgr1080", Type::BGR888i, 1920, 1080, 2, bgrBytes(1920, 1080, true, 0, 0, 0));
    const auto nv4k = writeDir(fx.dir.path / "nv4k", Type::NV12, 3840, 2160, 2, yuvBytes(3840, 2160, true, true, 0, 0, 0));

    const auto cases = std::vector<std::tuple<std::string, std::filesystem::path, Type, int, int, int>>{
        {"device_nv12_to_yuv420p_1920x1080", nvHd, Type::YUV420p, 0, 0, 80},
        {"device_yuv420p_to_nv12_1920x1080", yuvHd, Type::NV12, 0, 0, 80},
        {"device_nv12_to_bgr_1920x1080", nvHd, Type::BGR888i, 0, 0, 40},
        {"device_bgr_to_nv12_1920x1080", bgrHd, Type::NV12, 0, 0, 40},
        {"device_nv12_resize_1920x1080_to_1280x720", nvHd, Type::NV12, 1280, 720, 40},
        {"device_nv12_resize_1920x1080_to_640x480", nvHd, Type::NV12, 640, 480, 30},
        {"device_nv12_resize_3840x2160_to_1920x1080", nv4k, Type::NV12, 1920, 1080, 20},
        {"device_nv12_to_bgr_3840x2160", nv4k, Type::BGR888i, 0, 0, 15},
    };
    for(const auto& item : cases) {
        const auto played = play(fx, std::get<1>(item), std::get<2>(item), std::get<3>(item), std::get<4>(item), 4, std::get<5>(item));
        const int width = std::get<3>(item) > 0 ? std::get<3>(item) : static_cast<int>(played.frame->getWidth());
        const int height = std::get<4>(item) > 0 ? std::get<4>(item) : static_cast<int>(played.frame->getHeight());
        requireSize(*played.frame, std::get<2>(item), width, height);
        report(std::get<0>(item), std::get<5>(item), played.seconds);
    }
}

TEST_CASE("Device video replay rate", "[replay][perf][device]") {
    const auto source = perfVideo();
    if(source.empty()) SKIP("set DEPTHAI_REPLAY_PERF_VIDEO to an H.264 mp4");
    DeviceReplay fx;
    const auto cases = std::vector<std::tuple<std::string, Type, int, int, int>>{
        {"device_video_yuv420p", Type::YUV420p, 0, 0, 60},
        {"device_video_nv12", Type::NV12, 0, 0, 60},
        {"device_video_bgr", Type::BGR888i, 0, 0, 30},
        {"device_video_nv12_1920x1080", Type::NV12, 1920, 1080, 30},
    };
    for(const auto& item : cases) {
        const auto played = play(fx, source, std::get<1>(item), std::get<2>(item), std::get<3>(item), 8, std::get<4>(item));
        REQUIRE(played.frame->getType() == std::get<1>(item));
        if(std::get<2>(item) > 0) {
            REQUIRE(played.frame->getWidth() == static_cast<unsigned>(std::get<2>(item)));
            REQUIRE(played.frame->getHeight() == static_cast<unsigned>(std::get<3>(item)));
        }
        report(std::get<0>(item), std::get<4>(item), played.seconds);
    }
}
