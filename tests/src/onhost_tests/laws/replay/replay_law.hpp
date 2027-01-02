#pragma once
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <random>

#include "../../../helpers/law_test.hpp"
using namespace std::chrono_literals;
namespace fs = std::filesystem;
using Type = dai::ImgFrame::Type;
using Bytes = std::vector<uint8_t>;
using Frames = std::vector<std::shared_ptr<dai::ImgFrame>>;
using Clock = std::chrono::steady_clock;

inline fs::path uniqueFolder(const fs::path& root, const std::string& prefix) {
    std::random_device random;
    fs::path path;
    do {
        path = root / (prefix + std::to_string(random()));
    } while(!fs::create_directories(path));
    return path;
}
inline fs::path ownedReplayCache() {
    const char* cache = std::getenv("DEPTHAI_CACHE_DIR");
    if(cache == nullptr || std::getenv("DEPTHAI_REPLAY_CACHE") != nullptr)
        FAIL(
            "Set DEPTHAI_CACHE_DIR to a folder of this program and leave DEPTHAI_REPLAY_CACHE unset, as ctest does: the test fills and clears the replay "
            "cache in DEPTHAI_CACHE_DIR/replay-cache");
    return fs::path(cache) / "replay-cache";
}

struct TempDir {
    const fs::path path = uniqueFolder(ownedReplayCache().parent_path(), "replay_law_");
    TempDir() = default;
    ~TempDir() {
        dai::node::ReplayVideo::clearReplayCache();
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    fs::path operator/(const std::string& name) const {
        return path / name;
    }
};

struct LogCallback {
    const int id;
    explicit LogCallback(const std::function<void(dai::LogMessage)>& callback) : id(dai::addLogCallback(callback)) {}
    ~LogCallback() {
        dai::removeLogCallback(id);
    }
    LogCallback(const LogCallback&) = delete;
    LogCallback& operator=(const LogCallback&) = delete;
};

inline Bytes fileBytes(const fs::path& path) {
    std::ifstream in(path, std::ios::binary);
    return Bytes(std::istreambuf_iterator<char>(in), {});
}
inline Bytes writeFile(Rand& r, const fs::path& path, size_t size) {
    Bytes data(size);
    for(auto& b : data) b = static_cast<uint8_t>(r.g());
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(size));
    return data;
}

struct Plane {
    unsigned offset, stride, rowBytes, rows;
};
inline std::vector<Plane> planesOf(const dai::ImgFrame& f) {
    const unsigned w = f.getWidth(), h = f.getHeight(), s = f.fb.stride;
    switch(f.getType()) {
        case Type::NV12:
        case Type::NV21:
            return {{f.fb.p1Offset, s, w, h}, {f.fb.p2Offset, s, w, h / 2}};
        case Type::YUV420p:
            return {{f.fb.p1Offset, s, w, h}, {f.fb.p2Offset, s / 2, w / 2, h / 2}, {f.fb.p3Offset, s / 2, w / 2, h / 2}};
        case Type::BGR888p:
        case Type::RGB888p:
            return {{f.fb.p1Offset, s, w, h}, {f.fb.p2Offset, s, w, h}, {f.fb.p3Offset, s, w, h}};
        case Type::BGR888i:
        case Type::RGB888i:
            return {{f.fb.p1Offset, s, w * 3, h}};
        case Type::RAW16:
        case Type::YUV422i:
            return {{f.fb.p1Offset, s, w * 2, h}};
        default:
            return {{f.fb.p1Offset, s, w, h}};
    }
}
inline Bytes pixels(const dai::ImgFrame& f) {
    Bytes out;
    const auto data = f.getData();
    for(const auto& p : planesOf(f))
        for(unsigned y = 0; y < p.rows; ++y) {
            const size_t at = p.offset + static_cast<size_t>(y) * p.stride;
            if(at + p.rowBytes > data.size()) return {};
            out.insert(out.end(), data.begin() + static_cast<std::ptrdiff_t>(at), data.begin() + static_cast<std::ptrdiff_t>(at + p.rowBytes));
        }
    return out;
}
inline dai::ImgTransformation randomCamera(Rand& r, int w, int h) {
    const float fx = static_cast<float>(w * r.real(0.6, 0.9)), cx = static_cast<float>(w * r.real(0.3, 0.45)), fy = static_cast<float>(w * r.real(1.0, 1.4)),
                cy = static_cast<float>(h * r.real(0.55, 0.7));
    const Mat3 k = {{{fx, 0, cx}, {0, fy, cy}, {0, 0, 1}}};
    return dai::ImgTransformation(w, h, k, dai::CameraModel::Perspective, {0.1f, -0.2f, 0.001f, 0.002f, 0.05f});
}
inline void setCapture(Rand& r, dai::Buffer& m, int64_t sequence, std::chrono::nanoseconds t) {
    m.setSequenceNum(sequence);
    m.setTimestampDevice(Clock::time_point(t));
    m.setTimestamp(Clock::time_point(t + 17s + 1ns));
    if(r.integer(0, 3) == 0) return;
    const int shift = r.integer(0, 1 << 30);
    m.setTimestampSystem(std::chrono::system_clock::time_point(std::chrono::microseconds(1'700'000'000'000'000 + shift)));
}
inline dai::ImgFrame::CameraSettings randomSettings(Rand& r) {
    dai::ImgFrame::CameraSettings c;
    c.exposureTimeUs = r.integer(1, 33000);
    c.sensitivityIso = r.integer(100, 1600);
    c.lensPosition = r.integer(1, 255);
    c.wbColorTemp = r.integer(1000, 12000);
    c.lensPositionRaw = static_cast<float>(r.real(0, 1));
    return c;
}
inline unsigned bytesPerPixel(Type type) {
    return type == Type::BGR888i || type == Type::RGB888i ? 3 : type == Type::RAW16 || type == Type::YUV422i ? 2 : 1;
}
inline std::shared_ptr<dai::ImgFrame> randomFrame(Rand& r, Type type, int w, int h, int64_t sequence, std::chrono::nanoseconds t, int pad = 0) {
    auto f = std::make_shared<dai::ImgFrame>();
    f->setType(type).setSize(w, h);
    f->fb.stride = static_cast<unsigned>(pad + w) * bytesPerPixel(type);
    const bool planar = type == Type::BGR888p || type == Type::RGB888p, twoPlanes = type == Type::NV12 || type == Type::NV21;
    const bool yuv = type == Type::YUV420p || twoPlanes;
    const unsigned size = f->fb.stride * static_cast<unsigned>(h);
    f->fb.p2Offset = planar || yuv ? size : 0;
    f->fb.p3Offset = planar ? 2 * size : type == Type::YUV420p ? size + size / 4 : twoPlanes ? size : 0;
    Bytes data(planar ? 3 * size : yuv ? size + size / 2 : size);
    for(auto& b : data) b = static_cast<uint8_t>(r.g());
    f->setData(data);
    setCapture(r, *f, sequence, t);
    f->setSourceSize(2 * w, 2 * h);
    f->cam = randomSettings(r);
    f->category = r.integer(1, 9);
    f->instanceNum = r.integer(1, 9);
    f->transformation = randomCamera(r, w, h);
    return f;
}
inline std::string metadataDiff(const dai::ImgFrame& a, const dai::ImgFrame& b) {
    std::string d;
    const auto check = [&](bool equal, const char* name) {
        if(!equal) d += std::string(name) + " ";
    };
    check(a.getSequenceNum() == b.getSequenceNum(), "sequence");
    check(a.getTimestamp() == b.getTimestamp(), "timestamp");
    check(a.getTimestampDevice() == b.getTimestampDevice(), "timestampDevice");
    check(a.getTimestampSystem() == b.getTimestampSystem(), "timestampSystem");
    check(a.cam.exposureTimeUs == b.cam.exposureTimeUs && a.cam.sensitivityIso == b.cam.sensitivityIso && a.cam.lensPosition == b.cam.lensPosition
              && a.cam.wbColorTemp == b.cam.wbColorTemp && a.cam.lensPositionRaw == b.cam.lensPositionRaw,
          "cam");
    check(a.sourceFb.width == b.sourceFb.width && a.sourceFb.height == b.sourceFb.height, "sourceFb");
    check(a.category == b.category, "category");
    check(a.instanceNum == b.instanceNum, "instanceNum");
    check(a.transformation.isEqualTransformation(b.transformation), "transformation");
    return d;
}

inline void checkWithoutMetadata(const Frames& got, size_t count, int w, int h) {
    REQUIRE(got.size() == count);
    for(size_t i = 0; i < count; ++i) {
        CHECK(got[i]->getSequenceNum() == static_cast<int64_t>(i));
        CHECK(got[i]->transformation.isEqualTransformation(dai::ImgTransformation(w, h)));
        CHECK_FALSE(got[i]->getTimestampSystem().has_value());
        CHECK(got[i]->getTimestampDevice() == got[i]->getTimestamp());
        CHECK((static_cast<int>(got[i]->sourceFb.width) == w && static_cast<int>(got[i]->sourceFb.height) == h));
        CHECK((i == 0 || got[i]->getTimestamp() > got[i - 1]->getTimestamp()));
    }
}

template <typename Message>
std::shared_ptr<std::vector<std::shared_ptr<Message>>> collect(dai::Node::Output& out) {
    auto all = std::make_shared<std::vector<std::shared_ptr<Message>>>();
    out.createOutputQueue(1, false)->addCallback([all](const std::shared_ptr<dai::ADatatype>& m) { all->push_back(std::dynamic_pointer_cast<Message>(m)); });
    return all;
}
using Setup = std::function<void(dai::node::ReplayVideo&)>;
inline Frames replay(const fs::path& source, const Setup& setup = {}) {
    dai::Pipeline p(false);
    auto node = p.create<dai::node::ReplayVideo>();
    node->setReplayVideoFile(source).setFps(1000).setLoop(false);
    if(setup) setup(*node);
    const auto frames = collect<dai::ImgFrame>(node->out);
    p.start();
    p.wait();
    return *frames;
}
template <typename Messages>
dai::RecordStatus record(const fs::path& dir, const Messages& messages, const std::function<void(dai::node::RecordVideo&)>& setup) {
    dai::Pipeline p(false);
    auto node = p.create<dai::node::RecordVideo>();
    node->setOutputDirectory(dir).setRecordingName("rec").setStreamName("cam");
    setup(*node);
    node->input.setBlocking(true);
    p.start();
    for(const auto& m : messages) node->input.send(m);
    p.stop();
    p.wait();
    const auto status = node->getStatus();
    REQUIRE(status.has_value());
    REQUIRE(status->state == dai::RecordStatus::State::STOPPED);
    REQUIRE(status->frameCount == static_cast<int>(messages.size()));
    return *status;
}
template <typename Messages>
inline void writeMcap(const fs::path& file,
                      const Messages& messages,
                      dai::RecordConfig::CompressionLevel level = dai::RecordConfig::CompressionLevel::DEFAULT) {
    dai::Pipeline p(false);
    auto node = p.create<dai::node::RecordMetadataOnly>();
    node->setRecordFile(file).setCompressionLevel(level);
    p.start();
    for(const auto& m : messages) node->input.send(m);
    REQUIRE(soon([&] { return node->input.getSize() == 0; }));
    p.stop();
    p.wait();
}
