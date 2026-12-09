// Host timings for the ReplayVideo pixel conversions. Each line starts with PERF.
// DEPTHAI_REPLAY_PERF_VIDEOS overrides the clip directory. Without clips, the video cases skip.

#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "depthai/depthai.hpp"
#include "opencv/ReplayInternal.hpp"

namespace {

using Type = dai::ImgFrame::Type;

std::vector<std::uint8_t> bytesOf(const dai::ImgFrame& frame) {
    const auto data = frame.getData();
    return {data.begin(), data.end()};
}

std::shared_ptr<dai::ImgFrame> makeFrame(Type type, int width, int height, const std::vector<std::uint8_t>& bytes) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setType(type);
    frame->setSize(static_cast<unsigned>(width), static_cast<unsigned>(height));
    frame->setData(bytes);
    return frame;
}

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

std::vector<std::uint8_t> bgrBytes(int width, int height, std::uint8_t blue, std::uint8_t green, std::uint8_t red) {
    std::vector<std::uint8_t> data(static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 3);
    for(std::size_t index = 0; index < data.size(); index += 3) {
        data[index] = blue;
        data[index + 1] = green;
        data[index + 2] = red;
    }
    return data;
}

void requireSameChroma(const std::vector<std::uint8_t>& planar, const std::vector<std::uint8_t>& interleaved, int width, int height) {
    const std::size_t ySize = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    const std::size_t chroma = ySize / 4;
    REQUIRE(planar.size() == ySize + 2 * chroma);
    REQUIRE(interleaved.size() == planar.size());
    REQUIRE(std::equal(planar.begin(), planar.begin() + static_cast<std::ptrdiff_t>(ySize), interleaved.begin()));
    bool packed = true;
    for(std::size_t index = 0; index < chroma; ++index) {
        if(interleaved[ySize + 2 * index] != planar[ySize + index] || interleaved[ySize + 2 * index + 1] != planar[ySize + chroma + index]) {
            packed = false;
            break;
        }
    }
    REQUIRE(packed);
}

struct Rate {
    int frames = 0;
    double seconds = 0;
};

template <typename Call>
Rate timeCalls(int warmup, int frames, Call&& call) {
    for(int index = 0; index < warmup; ++index) call();
    const auto start = std::chrono::steady_clock::now();
    for(int index = 0; index < frames; ++index) call();
    const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    return {frames, seconds};
}

void report(const std::string& name, const Rate& rate) {
    const double fps = rate.seconds > 0 ? static_cast<double>(rate.frames) / rate.seconds : 0;
    const double ms = rate.frames > 0 ? rate.seconds * 1000.0 / static_cast<double>(rate.frames) : 0;
    std::cout << "PERF " << name << " frames=" << rate.frames << " seconds=" << rate.seconds << " fps=" << fps << " ms=" << ms << std::endl;
}

std::uint64_t sinkOf(const std::shared_ptr<dai::ImgFrame>& frame) {
    const auto data = frame->getData();
    return data.size() + (data.size() > 1 ? data[data.size() / 2] : 0);
}

void timeConversion(const char* name, const std::shared_ptr<dai::ImgFrame>& source, Type outType, int outW, int outH, int frames) {
    std::uint64_t sink = 0;
    const auto rate = timeCalls(3, frames, [&] { sink += sinkOf(dai::replay::convertPixels(source, outType, outW, outH)); });
    REQUIRE(sink > 0);
    report(name, rate);
}

std::filesystem::path videoRoot() {
    if(const char* env = std::getenv("DEPTHAI_REPLAY_PERF_VIDEOS")) {
        if(env[0] != '\0') return env;
    }
#ifdef REPLAY_PERF_VIDEOS
    return REPLAY_PERF_VIDEOS;
#else
    return {};
#endif
}

struct ClipLink {
    std::filesystem::path path;
    explicit ClipLink(const std::filesystem::path& source) {
        const auto dir = std::filesystem::temp_directory_path() / "depthai-replay-perf";
        std::filesystem::create_directories(dir);
        path = dir / (source.parent_path().filename().string() + "_" + source.filename().string());
        std::error_code error;
        std::filesystem::remove(path, error);
        std::filesystem::create_hard_link(source, path, error);
        if(error) std::filesystem::copy_file(source, path, std::filesystem::copy_options::overwrite_existing);
    }
    ~ClipLink() {
        std::error_code error;
        std::filesystem::remove(path, error);
    }
};

struct Running {
    dai::Pipeline pipeline{false};
    ~Running() {
        if(pipeline.isRunning()) pipeline.stop();
    }
};

Rate replayClip(const std::filesystem::path& source, Type type, int width, int height, int warmup, int frames) {
    Running running;
    auto replay = running.pipeline.create<dai::node::ReplayVideo>();
    replay->setSource(source).setRunOnHost(true).setLoop(false).setStopPipelineAtEnd(false).setFps(1000000.f).setOutFrameType(type);
    if(width > 0) replay->setSize(width, height);
    auto queue = replay->out.createOutputQueue(8, true);
    running.pipeline.start();
    std::shared_ptr<dai::ImgFrame> frame;
    for(int index = 0; index < warmup; ++index) {
        bool timeout = false;
        frame = queue->get<dai::ImgFrame>(std::chrono::seconds(30), timeout);
        REQUIRE_FALSE(timeout);
        REQUIRE(frame != nullptr);
    }
    const auto start = std::chrono::steady_clock::now();
    for(int index = 0; index < frames; ++index) {
        bool timeout = false;
        frame = queue->get<dai::ImgFrame>(std::chrono::seconds(30), timeout);
        REQUIRE_FALSE(timeout);
        REQUIRE(frame != nullptr);
    }
    const auto seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    REQUIRE(frame->getType() == type);
    REQUIRE(frame->getWidth() == static_cast<unsigned>(width));
    REQUIRE(frame->getHeight() == static_cast<unsigned>(height));
    return {frames, seconds};
}

void reportClip(const std::string& name, const std::filesystem::path& source, Type type, int width, int height, int frames) {
    const int warmup = 20;
    replayClip(source, type, width, height, warmup, 10);
    report(name, replayClip(source, type, width, height, warmup, frames));
}

}  // namespace

TEST_CASE("Chroma pack roundtrip stays exact", "[replay][perf][convert]") {
    const auto sizes = {std::make_pair(320, 180), std::make_pair(3840, 2160)};
    for(const auto& size : sizes) {
        const auto planar = yuvBytes(size.first, size.second, false, true, 0, 0, 0);
        auto source = makeFrame(Type::YUV420p, size.first, size.second, planar);
        const auto nv12 = bytesOf(*dai::replay::convertPixels(source, Type::NV12, size.first, size.second));
        requireSameChroma(planar, nv12, size.first, size.second);
        auto interleaved = makeFrame(Type::NV12, size.first, size.second, nv12);
        const auto back = bytesOf(*dai::replay::convertPixels(interleaved, Type::YUV420p, size.first, size.second));
        REQUIRE(back.size() == planar.size());
        REQUIRE(std::equal(back.begin(), back.end(), planar.begin()));
    }
}

TEST_CASE("Solid BGR keeps the same chroma in NV12 and YUV420p", "[replay][perf][convert]") {
    auto source = makeFrame(Type::BGR888i, 64, 48, bgrBytes(64, 48, 0, 0, 255));
    const auto planar = bytesOf(*dai::replay::convertPixels(source, Type::YUV420p, 64, 48));
    const auto interleaved = bytesOf(*dai::replay::convertPixels(source, Type::NV12, 64, 48));
    requireSameChroma(planar, interleaved, 64, 48);
    REQUIRE(planar[0] == 82);
    REQUIRE(planar[64 * 48] == 90);
    REQUIRE(planar[64 * 48 + 64 * 48 / 4] == 240);
}

TEST_CASE("Host conversion rate", "[replay][perf][convert]") {
    auto yuv4k = makeFrame(Type::YUV420p, 3840, 2160, yuvBytes(3840, 2160, false, true, 0, 0, 0));
    auto nv4k = makeFrame(Type::NV12, 3840, 2160, yuvBytes(3840, 2160, true, true, 0, 0, 0));
    auto yuvHd = makeFrame(Type::YUV420p, 1920, 1080, yuvBytes(1920, 1080, false, true, 0, 0, 0));
    auto nvHd = makeFrame(Type::NV12, 1920, 1080, yuvBytes(1920, 1080, true, true, 0, 0, 0));
    auto bgr4k = makeFrame(Type::BGR888i, 3840, 2160, bgrBytes(3840, 2160, 20, 40, 60));
    auto bgrHd = makeFrame(Type::BGR888i, 1920, 1080, bgrBytes(1920, 1080, 20, 40, 60));

    timeConversion("convert_yuv420p_to_nv12_3840x2160", yuv4k, Type::NV12, 3840, 2160, 40);
    timeConversion("convert_nv12_to_yuv420p_3840x2160", nv4k, Type::YUV420p, 3840, 2160, 40);
    timeConversion("convert_yuv420p_to_nv12_1920x1080", yuvHd, Type::NV12, 1920, 1080, 80);
    timeConversion("convert_nv12_to_yuv420p_1920x1080", nvHd, Type::YUV420p, 1920, 1080, 80);
    timeConversion("convert_yuv420p_to_nv12_3840x2160_to_1920x1080", yuv4k, Type::NV12, 1920, 1080, 20);
    timeConversion("convert_bgr_to_nv12_3840x2160", bgr4k, Type::NV12, 3840, 2160, 20);
    timeConversion("convert_bgr_to_nv12_1920x1080", bgrHd, Type::NV12, 1920, 1080, 30);
    timeConversion("convert_nv12_to_bgr_3840x2160", nv4k, Type::BGR888i, 3840, 2160, 15);
}

TEST_CASE("Host video replay rate", "[replay][perf][video]") {
    const auto root = videoRoot();
    const auto clip4k = root / "perf3840x2160at30" / "frames.mp4";
    const auto clipHd = root / "perf1280x800at60" / "frames.mp4";
    if(!std::filesystem::is_regular_file(clip4k) || !std::filesystem::is_regular_file(clipHd)) SKIP("local perf videos are not present");
    const ClipLink link4k(clip4k);
    const ClipLink linkHd(clipHd);
    reportClip("video_3840x2160_yuv420p", link4k.path, Type::YUV420p, 3840, 2160, 120);
    reportClip("video_3840x2160_nv12", link4k.path, Type::NV12, 3840, 2160, 120);
    reportClip("video_3840x2160_bgr", link4k.path, Type::BGR888i, 3840, 2160, 60);
    reportClip("video_3840x2160_nv12_1920x1080", link4k.path, Type::NV12, 1920, 1080, 60);
    reportClip("video_1280x800_yuv420p", linkHd.path, Type::YUV420p, 1280, 800, 180);
    reportClip("video_1280x800_nv12", linkHd.path, Type::NV12, 1280, 800, 180);
    reportClip("video_1280x800_bgr", linkHd.path, Type::BGR888i, 1280, 800, 120);
}
