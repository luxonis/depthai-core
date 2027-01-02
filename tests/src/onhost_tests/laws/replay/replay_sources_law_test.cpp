#include <limits>
#include <opencv2/imgcodecs.hpp>

#include "replay_law.hpp"

namespace {
using Sample = std::array<int, 3>;
enum class Color { BGR, YUV, GRAY };
const std::vector<Type> types = {Type::NV12, Type::YUV420p, Type::GRAY8, Type::RAW8, Type::BGR888i, Type::RGB888i, Type::BGR888p, Type::RGB888p};

Color colorOf(Type t) {
    return t == Type::NV12 || t == Type::YUV420p ? Color::YUV : t == Type::GRAY8 || t == Type::RAW8 ? Color::GRAY : Color::BGR;
}
std::array<size_t, 3> places(const dai::ImgFrame& f, unsigned x, unsigned y) {
    const auto p = planesOf(f);
    const auto at = [&](size_t plane, unsigned column, unsigned row) {
        return static_cast<size_t>(p[plane].offset) + static_cast<size_t>(row) * p[plane].stride + column;
    };
    switch(f.getType()) {
        case Type::NV12:
            return {at(0, x, y), at(1, x / 2 * 2, y / 2), at(1, x / 2 * 2 + 1, y / 2)};
        case Type::YUV420p:
            return {at(0, x, y), at(1, x / 2, y / 2), at(2, x / 2, y / 2)};
        case Type::BGR888i:
            return {at(0, 3 * x, y), at(0, 3 * x + 1, y), at(0, 3 * x + 2, y)};
        case Type::RGB888i:
            return {at(0, 3 * x + 2, y), at(0, 3 * x + 1, y), at(0, 3 * x, y)};
        case Type::BGR888p:
            return {at(0, x, y), at(1, x, y), at(2, x, y)};
        case Type::RGB888p:
            return {at(2, x, y), at(1, x, y), at(0, x, y)};
        default:
            return {at(0, x, y), at(0, x, y), at(0, x, y)};
    }
}
Sample convert(const Sample& s, Color from, Color to) {
    const auto round = [](double a, double b, double c) {
        return Sample{cv::saturate_cast<uint8_t>(a), cv::saturate_cast<uint8_t>(b), cv::saturate_cast<uint8_t>(c)};
    };
    if(from == to) return s;
    const double b = s[0], g = s[1], r = s[2], y = 255. / 219 * (s[0] - 16), u = (s[1] - 128) / 224. * 255, v = (s[2] - 128) / 224. * 255;
    const double gray = 0.299 * r + 0.587 * g + 0.114 * b;
    if(from == Color::BGR && to == Color::GRAY) return round(gray, gray, gray);
    if(from == Color::BGR) return round(16 + gray * 219 / 255, 128 + (b - gray) / 1.772 * 224 / 255, 128 + (r - gray) / 1.402 * 224 / 255);
    if(from == Color::GRAY) return to == Color::YUV ? Sample{s[0], 128, 128} : Sample{s[0], s[0], s[0]};
    if(to == Color::GRAY) return {s[0], s[0], s[0]};
    return round(y + 1.772 * u, y - (0.114 * 1.772 * u + 0.299 * 1.402 * v) / 0.587, y + 1.402 * v);
}
std::shared_ptr<dai::ImgFrame> withGaps(Rand& r, const std::shared_ptr<dai::ImgFrame>& f) {
    const auto planes = planesOf(*f);
    const auto in = f->getData();
    std::vector<unsigned> offsets;
    unsigned at = 0;
    for(const auto& plane : planes) {
        at += 2 * static_cast<unsigned>(r.integer(0, 4));
        offsets.push_back(at);
        at += plane.stride * plane.rows;
    }
    Bytes data(at, 0xA5);
    for(size_t i = 0; i < planes.size(); ++i) std::copy_n(in.begin() + planes[i].offset, planes[i].stride * planes[i].rows, data.begin() + offsets[i]);
    auto out = std::make_shared<dai::ImgFrame>(*f);
    out->setData(data);
    out->fb.p1Offset = offsets[0];
    out->fb.p2Offset = offsets.size() > 1 ? offsets[1] : 0;
    out->fb.p3Offset = offsets.size() > 2 ? offsets[2] : out->fb.p2Offset;
    return out;
}
std::shared_ptr<dai::ImgFrame> source(Rand& r, Type type, int w, int h, bool flat) {
    const int pad = 2 * r.integer(0, 30);
    auto f = randomFrame(r, type, w, h, 5, 1s, pad);
    Bytes data(f->getData().begin(), f->getData().end());
    if(colorOf(type) == Color::YUV)
        for(auto& b : data) b = static_cast<uint8_t>(16 + b % 220);
    if(colorOf(type) == Color::BGR || flat)
        for(unsigned y = 0; y < static_cast<unsigned>(h); ++y)
            for(unsigned x = 0; x < static_cast<unsigned>(w); ++x)
                for(size_t c : {0, 1, 2}) data[places(*f, x, y)[c]] = data[places(*f, flat ? 0 : x / 2 * 2, flat ? 0 : y / 2 * 2)[c]];
    f->setData(data);
    return withGaps(r, f);
}
void checkConverted(const dai::ImgFrame& in, const dai::ImgFrame& out, Type type, int w, int h) {
    REQUIRE((out.getType() == type && static_cast<int>(out.getWidth()) == w && static_cast<int>(out.getHeight()) == h));
    Rand any(0);
    const auto packed = randomFrame(any, type, w, h, 0, 0ns)->fb;
    CHECK((out.fb.stride == packed.stride && out.fb.p1Offset == 0 && out.fb.p2Offset == packed.p2Offset && out.fb.p3Offset == packed.p3Offset));
    CHECK(pixels(out).size() == out.getData().size());
    const Color from = colorOf(in.getType()), to = colorOf(type);
    const auto a = in.getData(), b = out.getData();
    int worst = 0;
    for(unsigned y = 0; y < static_cast<unsigned>(h); ++y)
        for(unsigned x = 0; x < static_cast<unsigned>(w); ++x) {
            const auto p = places(in, x * in.getWidth() / static_cast<unsigned>(w), y * in.getHeight() / static_cast<unsigned>(h)), q = places(out, x, y);
            const auto want = convert({a[p[0]], a[p[1]], a[p[2]]}, from, to);
            for(size_t c = 0; c < (to == Color::GRAY ? 1u : 3u); ++c) worst = std::max(worst, std::abs(want[c] - b[q[c]]));
        }
    const bool exact = from == to || from == Color::GRAY || (to == Color::GRAY && from == Color::YUV);
    CHECK(worst <= (exact ? 0 : 1));
}
cv::Mat bgr(const dai::ImgFrame& f) {
    Bytes x = pixels(f);
    REQUIRE(f.getType() == Type::BGR888i);
    return cv::Mat(static_cast<int>(f.getHeight()), static_cast<int>(f.getWidth()), CV_8UC3, x.data()).clone();
}
void checkResize(Rand& r, int w, int h, int outW, int outH, bool metadata, Type type) {
    TempDir dir;
    const double x = w * r.real(0.4, 0.6), y = h * r.real(0.4, 0.6), sigma = 4;
    cv::Mat blob(h, w, CV_8UC1);
    for(int v = 0; v < h; ++v)
        for(int u = 0; u < w; ++u)
            blob.at<uint8_t>(v, u) =
                static_cast<uint8_t>(std::lround(255 * std::exp(-(std::pow(u + 0.5 - x, 2) + std::pow(v + 0.5 - y, 2)) / (2 * sigma * sigma))));
    auto sent = randomFrame(r, Type::GRAY8, w, h, 3, 1s);
    sent->setData(Bytes(blob.data, blob.data + blob.total()));
    fs::create_directories(dir / "in");
    if(metadata)
        sent->save(dir / "in/cam_3.dai");
    else
        cv::imwrite((dir / "in/cam_3.png").string(), blob);
    const auto got = replay(dir / "in", [&](auto& node) { node.setSize(outW, outH).setOutFrameType(type); });
    REQUIRE(got.size() == 1);
    CAPTURE(w, h, outW, outH, metadata, type);
    CHECK(std::make_pair(got[0]->getWidth(), got[0]->getHeight()) == std::make_pair(static_cast<unsigned>(outW), static_cast<unsigned>(outH)));
    CHECK(got[0]->transformation.getSize() == std::make_pair(static_cast<size_t>(outW), static_cast<size_t>(outH)));
    const double sx = static_cast<double>(outW) / w, sy = static_cast<double>(outH) / h;
    Mat3 k = metadata ? sent->transformation.getIntrinsicMatrix() : Mat3{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    if(metadata)
        k = {{{k[0][0] * static_cast<float>(sx), 0, (k[0][2] + 0.5f) * static_cast<float>(sx) - 0.5f},
              {0, k[1][1] * static_cast<float>(sy), (k[1][2] + 0.5f) * static_cast<float>(sy) - 0.5f},
              {0, 0, 1}}};
    const auto intrinsics = got[0]->transformation.getIntrinsicMatrix();
    for(size_t i = 0; i < 9; ++i) CHECK(std::abs(static_cast<double>(intrinsics[i / 3][i % 3]) - static_cast<double>(k[i / 3][i % 3])) < 1e-3);
    Bytes data = pixels(*got[0]);
    cv::Mat plane;
    cv::extractChannel(cv::Mat(outH, outW, type == Type::GRAY8 ? CV_8UC1 : CV_8UC3, data.data()), plane, 0);
    const auto m = cv::moments(plane);
    CHECK(std::abs(m.m10 / m.m00 + 0.5 - sx * x) < 0.1 * sx);
    CHECK(std::abs(m.m01 / m.m00 + 0.5 - sy * y) < 0.1 * sy);
}
}  // namespace

TEST_CASE("the model of the colours has the values of BT.601") {
    CHECK(convert({0, 0, 255}, Color::BGR, Color::YUV) == Sample{81, 90, 240});
    CHECK(convert({255, 0, 0}, Color::BGR, Color::YUV) == Sample{41, 240, 110});
    CHECK(convert({235, 128, 128}, Color::YUV, Color::BGR) == Sample{255, 255, 255});
}
TEST_CASE("the replay converts each sample with BT.601 for each pair of types, each row stride and each size") {
    const auto from = GENERATE(from_range(types));
    CAPTURE(from);
    Rand r(seeds(1) * 100 + static_cast<unsigned>(from));
    TempDir dir;
    const int w = 2 * r.integer(1, 65), h = 2 * r.integer(1, 20), outW = 2 * r.integer(1, 65), outH = 2 * r.integer(1, 20);
    const auto noise = source(r, from, w, h, false), flat = source(r, from, w, h, true);
    fs::create_directories(dir / "noise");
    fs::create_directories(dir / "flat");
    noise->save(dir / "noise/cam_5.dai");
    flat->save(dir / "flat/cam_5.dai");
    dai::Pipeline p(false);
    std::vector<std::pair<Type, std::shared_ptr<Frames>>> same, resized;
    for(const auto to : types) {
        auto a = p.create<dai::node::ReplayVideo>(), b = p.create<dai::node::ReplayVideo>();
        a->setReplayVideoFile(dir / "noise").setOutFrameType(to).setLoop(false);
        b->setReplayVideoFile(dir / "flat").setOutFrameType(to).setSize(outW, outH).setLoop(false);
        same.emplace_back(to, collect<dai::ImgFrame>(a->out));
        resized.emplace_back(to, collect<dai::ImgFrame>(b->out));
    }
    p.start();
    p.wait();
    for(size_t i = 0; i < types.size(); ++i) {
        CAPTURE(types[i]);
        REQUIRE(same[i].second->size() == 1);
        REQUIRE(resized[i].second->size() == 1);
        checkConverted(*noise, *same[i].second->at(0), types[i], w, h);
        CHECK(metadataDiff(*noise, *same[i].second->at(0)) == "");
        checkConverted(*flat, *resized[i].second->at(0), types[i], outW, outH);
    }
}
TEST_CASE("the replay reads the plane layout of an RVC4 camera when the size of its chroma planes tells it apart") {
    Rand r(seeds(2));
    TempDir dir;
    const auto align = [](unsigned v, unsigned a) { return (v + a - 1) / a * a; };
    unsigned w = 0, h = 0;
    while(align(align(w / 2, 128) * align(h / 2, 16), 4096) == align(align(w, 128) / 2 * align(h / 2, 16), 4096)) {
        w = 2 * static_cast<unsigned>(r.integer(1, 300));
        h = 2 * static_cast<unsigned>(r.integer(1, 60));
    }
    const auto tight = randomFrame(r, Type::YUV420p, static_cast<int>(w), static_cast<int>(h), 5, 1s);
    const unsigned chroma = align(w / 2, 128);
    auto device = std::make_shared<dai::ImgFrame>(*tight);
    device->fb.stride = align(w, 128);
    device->fb.p2Offset = align(device->fb.stride * align(h, 32), 4096);
    device->fb.p3Offset = device->fb.p2Offset + align(chroma * align(h / 2, 16), 4096);
    Bytes data(device->fb.p3Offset + chroma * h / 2, 0xA5);
    const std::vector<Plane> to = {{0, device->fb.stride, w, h}, {device->fb.p2Offset, chroma, w / 2, h / 2}, {device->fb.p3Offset, chroma, w / 2, h / 2}};
    size_t from = 0;
    for(const auto& p : to)
        for(unsigned y = 0; y < p.rows; ++y, from += p.rowBytes)
            std::copy_n(tight->getData().begin() + static_cast<std::ptrdiff_t>(from),
                        p.rowBytes,
                        data.begin() + static_cast<std::ptrdiff_t>(p.offset) + static_cast<std::ptrdiff_t>(y) * p.stride);
    device->setData(data);
    fs::create_directories(dir / "in");
    CAPTURE(w, h);
    device->save(dir / "in/cam_5.dai");
    const auto got = replay(dir / "in", [](auto& node) { node.setOutFrameType(Type::YUV420p); });
    REQUIRE(got.size() == 1);
    CHECK((pixels(*got[0]) == pixels(*tight)));
}

TEST_CASE("an image folder plays in the order of its numbers and each image gets the message with its number") {
    Rand r(seeds(3));
    TempDir dir;
    fs::create_directories(dir / "in");
    const int w = 2 * r.integer(4, 20), h = 2 * r.integer(4, 20);
    const bool metadata = r.integer(0, 3) != 0;
    Frames messages;
    std::vector<cv::Mat> images;
    std::vector<size_t> kept;
    int64_t number = r.integer(0, 9);
    for(size_t i = 0; i < 12; ++i, number += r.integer(1, 5)) {
        messages.push_back(randomFrame(r, Type::GRAY8, w, h, number, 1s + static_cast<int>(i) * 33333333ns));
        if(r.integer(0, 2) == 0 && i != 11) continue;
        kept.push_back(i);
        const int channels = std::vector<int>{1, 3, 4}[static_cast<size_t>(r.integer(0, 2))];
        const auto image = randomImage(r, w, h, CV_8UC(channels));
        images.push_back(image);
        if(channels != 3) cv::cvtColor(image, images.back(), channels == 1 ? cv::COLOR_GRAY2BGR : cv::COLOR_BGRA2BGR);
        cv::imwrite((dir / ("in/cam_" + std::to_string(number) + ".png")).string(), image);
    }
    if(metadata) writeMcap(dir / "in/cam.mcap", messages);
    const auto got = replay(dir / "in", [](auto& node) { node.setOutFrameType(Type::BGR888i); });
    CHECK(replay(dir / "in").front()->getType() == Type::YUV420p);
    REQUIRE(got.size() == images.size());
    for(size_t i = 0; i < images.size(); ++i) {
        CHECK(maxAbs(bgr(*got[i]), images[i]) == 0);
        if(metadata) CHECK(metadataDiff(*messages[kept[i]], *got[i]) == "");
    }
    if(!metadata) checkWithoutMetadata(got, images.size(), w, h);
}

TEST_CASE("setSize scales the picture and its camera together when both sides grow or both shrink") {
    const unsigned seed = seeds(4);
    Rand r(seed);
    const int w = 2 * r.integer(20, 60), h = 2 * r.integer(20, 60);
    const bool larger = seed % 2 != 0, metadata = seed / 2 % 2 != 0;
    const auto scaled = [&](int size) { return 2 * static_cast<int>(size * (larger ? r.real(1, 2) : r.real(0.3, 1)) / 2); };
    const int outW = scaled(w), outH = scaled(h);
    const Type type = r.integer(0, 1) ? Type::BGR888i : Type::GRAY8;
    checkResize(r, w, h, outW, outH, metadata, type);
}

TEST_CASE("start() refuses a source that is not one complete stream, and the error names the reason") {
    using Node = dai::node::ReplayVideo;
    Node::clearReplayCache();
    TempDir dir;
    Rand r(1);
    const auto in = dir / "in";
    const auto save = [&](const std::string& name, Type type = Type::GRAY8, int w = 16, int h = 10, int64_t sequence = 1, int ms = 0) {
        randomFrame(r, type, w, h, sequence, 1s + ms * 1ms)->save(in / name);
    };
    const auto image = [&](const std::string& name, int w = 16, int h = 10, int type = CV_8UC1) {
        cv::imwrite((in / name).string(), randomImage(r, w, h, type));
    };
    const auto metadata = [&](const std::vector<int>& sequences, int w = 16) {
        Frames m;
        for(int s : sequences) m.push_back(randomFrame(r, Type::GRAY8, w, 10, s, 1s + s * 1ms));
        writeMcap(in / "cam.mcap", m);
    };
    const auto video = [&] { record(dir.path, Frames{randomFrame(r, Type::GRAY8, 16, 10, 1, 1s)}, [](auto&) {}); };
    struct Row {
        std::string error;
        std::function<void(Node&)> make;
        bool setting;
    };
    const std::vector<Row> rows = {
        {"",
         [&](Node& n) { save("cam_1.dai"), save("cam_2.dai", Type::GRAY8, 16, 10, 2), save(".cam_3.dai"), save("other.dai"), n.setRunOnHost(true); },
         false},
        {"empty", [&](Node&) { save("cam.dai"); }, false},
        {"more than one stream", [&](Node&) { save("cam_1.dai"), save("dog_2.dai"); }, false},
        {"more than one extension", [&](Node&) { save("cam_1.dai"), image("cam_2.png"); }, false},
        {"duplicate frame number 1", [&](Node&) { save("cam_1.dai"), save("cam_01.dai"); }, false},
        {"size does not match", [&](Node&) { save("cam_1.dai"), save("cam_2.dai", Type::GRAY8, 18); }, false},
        {"size does not match", [&](Node&) { image("cam_1.jpg"), image("cam_2.jpg", 18); }, false},
        {"type does not match", [&](Node&) { save("cam_1.dai"), save("cam_2.dai", Type::RAW8); }, false},
        {"numbers do not increase", [&](Node&) { save("cam_1.dai"), save("cam_2.dai"); }, false},
        {"timestamps decrease", [&](Node&) { save("cam_1.dai", Type::GRAY8, 16, 10, 1, 5), save("cam_2.dai", Type::GRAY8, 16, 10, 2, 4); }, false},
        {"BITSTREAM", [&](Node&) { save("cam_1.dai", Type::BITSTREAM); }, false},
        {"15x10 is not supported", [&](Node&) { image("cam_1.png", 15); }, false},
        {"16x15 is not supported", [&](Node&) { image("cam_1.png", 16, 15); }, false},
        {"", [&](Node& n) { image("cam_1.png", 15), n.setSize(16, 10); }, false},
        {"15x10 is not supported", [&](Node& n) { image("cam_1.png"), n.setSize(15, 10); }, true},
        {"0x10 is not supported", [&](Node& n) { image("cam_1.png"), n.setSize(0, 10); }, true},
        {"RAW16", [&](Node& n) { image("cam_1.png"), n.setOutFrameType(Type::RAW16); }, true},
        {"RAW16", [&](Node& n) { save("cam_1.dai", Type::RAW16), n.setOutFrameType(Type::GRAY8); }, false},
        {"bit depth 16", [&](Node&) { image("cam_1.png", 16, 10, CV_16UC1); }, false},
        {"fps", [&](Node& n) { image("cam_1.png"), n.setFps(-1); }, true},
        {"fps", [&](Node& n) { image("cam_1.png"), n.setFps(std::numeric_limits<float>::quiet_NaN()); }, true},
        {"without an RVC4 device", [&](Node& n) { image("cam_1.png"), n.setRunOnHost(false); }, true},
        {"", [&](Node&) { image("cam_1.png"), image("cam_2.png"), metadata({1, 2, 3}); }, false},
        {"metadata count 1 does not match frame count 2", [&](Node&) { image("cam_1.png"), image("cam_2.png"), metadata({1}); }, false},
        {"message 0 is 18x10", [&](Node&) { image("cam_1.png"), metadata({1}, 18); }, false},
        {"metadata file is missing", [&](Node& n) { image("cam_1.png"), n.setMetadataFile(dir / "x.mcap"); }, false},
        {"metadata file is missing", [&](Node& n) { video(), n.setSource(dir / "rec/cam.avi").setMetadataFile(dir / "x.mcap"); }, false},
        {"metadata only", [&](Node& n) { metadata({1}), n.setSource(in / "cam.mcap"); }, false},
        {"source is missing", [&](Node& n) { n.setSource(dir / "missing"); }, false},
        {"unknown extension", [&](Node& n) { image("cam_1.png"), n.setSource(in / "cam_1.png"); }, false},
        {"entry is missing: cam", [&](Node& n) { image("cam_1.png"), n.setArchiveEntry("cam"); }, false}};
    for(size_t i = 0; i < rows.size(); ++i) {
        CAPTURE(i, rows[i].error);
        fs::remove_all(in);
        fs::create_directories(in);
        dai::Pipeline p(false);
        auto node = p.create<Node>();
        node->setSource(in);
        rows[i].make(*node);
        if(rows[i].error.empty())
            CHECK_NOTHROW(p.start());
        else
            CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring(rows[i].error));
        if(rows[i].setting) CHECK(Node::getReplayCacheInfo().entries.empty());
        for(const auto& e : Node::getReplayCacheInfo().entries) CHECK(e.inUse == rows[i].error.empty());
        if(p.isRunning()) p.stop();
        p.wait();
        Node::clearReplayCache();
    }
}
TEST_CASE("start() refuses a message replay without a file of messages") {
    using Node = dai::node::ReplayMetadataOnly;
    TempDir dir;
    Rand r(1);
    fs::create_directories(dir / "in");
    writeMcap(dir / "in/cam.mcap", Frames{randomFrame(r, Type::GRAY8, 16, 10, 1, 1s)});
    const std::vector<std::pair<std::string, std::function<void(Node&)>>> rows = {
        {"", [&](Node& n) { n.setReplayFile(dir / "in/cam.mcap"); }},
        {"", [&](Node& n) { n.setReplayFile(dir / "in").setArchiveEntry("cam"); }},
        {"entry is missing: dog", [&](Node& n) { n.setReplayFile(dir / "in").setArchiveEntry("dog"); }},
        {"not an mcap file", [&](Node& n) { n.setReplayFile(dir / "in"); }},
        {"source is not set", [&](Node&) {}},
        {"source is not set", [&](Node& n) { n.setReplayFile(""); }},
        {"source is missing", [&](Node& n) { n.setReplayFile(dir / "x.mcap"); }},
        {"fps", [&](Node& n) { n.setReplayFile(dir / "in/cam.mcap").setFps(-1); }},
        {"without an RVC4 device", [&](Node& n) { n.setReplayFile(dir / "in/cam.mcap").setRunOnHost(false); }},
        {"cannot run on the host", [&](Node& n) { n.setSource(dir / "in/cam.mcap", dai::ReplaySourceLocation::DEVICE); }}};
    for(const auto& row : rows) {
        CAPTURE(row.first);
        dai::Pipeline p(false);
        row.second(*p.create<Node>());
        if(row.first.empty())
            CHECK_NOTHROW(p.start());
        else
            CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring(row.first));
    }
}
TEST_CASE("a replay stops when one of its files changes") {
    TempDir dir;
    Rand r(1);
    fs::create_directories(dir / "in");
    for(int i : {1, 2, 3}) randomFrame(r, Type::GRAY8, 16, 10, i, 1s + i * 1ms)->save(dir / ("in/cam_" + std::to_string(i) + ".dai"));
    const auto file = dir / ("in/cam_" + std::to_string(GENERATE(1, 3)) + ".dai");
    const bool touch = GENERATE(true, false);
    std::atomic<int> count{0};
    dai::Pipeline p(false);
    auto node = p.create<dai::node::ReplayVideo>();
    node->setReplayVideoFile(dir / "in").setFps(1000).setLoop(true);
    node->out.createOutputQueue(1, false)->addCallback([&](const std::shared_ptr<dai::ADatatype>&) { ++count; });
    p.start();
    REQUIRE(soon([&] { return count > 6; }));
    CHECK(p.isRunning());
    if(touch)
        fs::last_write_time(file, fs::last_write_time(file) + 1s);
    else
        fs::remove(file);
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
}
TEST_CASE("a frame that is shorter than its plane layout stops the replay after the frames before it") {
    const auto type = GENERATE(from_range(types));
    TempDir dir;
    Rand r(static_cast<unsigned>(type));
    fs::create_directories(dir / "in");
    const int pad = 2 * r.integer(1, 4);
    for(int i : {1, 2, 3}) {
        auto f = randomFrame(r, type, 16, 10, i, 1s + i * 1ms, pad);
        size_t needed = 0;
        for(const auto& plane : planesOf(*f))
            needed = std::max(needed, static_cast<size_t>(plane.offset) + static_cast<size_t>(plane.rows - 1) * plane.stride + plane.rowBytes);
        if(i == 2) f->setData(Bytes(needed - 1));
        f->save(dir / ("in/cam_" + std::to_string(i) + ".dai"));
    }
    CAPTURE(type, pad);
    dai::Pipeline p(false);
    auto node = p.create<dai::node::ReplayVideo>();
    node->setReplayVideoFile(dir / "in").setFps(1000).setLoop(false);
    const auto got = collect<dai::ImgFrame>(node->out);
    p.start();
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    REQUIRE(got->size() == 1);
    CHECK(got->at(0)->getSequenceNum() == 1);
}
