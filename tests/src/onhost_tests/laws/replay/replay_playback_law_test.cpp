#include <opencv2/imgcodecs.hpp>

#include "replay_law.hpp"
#include "utility/RecordReplayImpl.hpp"

namespace {
using Buffers = std::vector<std::shared_ptr<dai::Buffer>>;
struct Stamp {
    int64_t sequence = 0;
    Clock::time_point t, tDevice;
    std::optional<std::chrono::system_clock::time_point> tSystem;
    bool operator==(const Stamp& o) const {
        return sequence == o.sequence && t == o.t && tDevice == o.tDevice && tSystem == o.tSystem;
    }
};
Stamp stampOf(const dai::Buffer& m, int64_t dSequence = 0, Clock::duration d = {}) {
    const auto system = m.getTimestampSystem();
    const auto shifted =
        system ? std::optional<std::chrono::system_clock::time_point>(*system + std::chrono::duration_cast<std::chrono::system_clock::duration>(d))
               : std::nullopt;
    return {m.getSequenceNum() + dSequence, m.getTimestamp() + d, m.getTimestampDevice() + d, shifted};
}
bool hasDepth(int64_t sequence) {
    return sequence % 3 != 0;
}
std::shared_ptr<dai::Buffer> message(Rand& r, int kind, int64_t sequence, std::chrono::nanoseconds t) {
    if(kind == 0) return randomFrame(r, Type::NV12, 16, 10, sequence, t);
    if(kind == 3) return randomFrame(r, Type::GRAY8, 16, 10, sequence, t);
    if(kind == 1) {
        auto rgbd = std::make_shared<dai::RGBDData>();
        setCapture(r, *rgbd, sequence, t);
        rgbd->setRGBFrame(randomFrame(r, Type::BGR888i, 16, 10, sequence + 5, t + 3us));
        if(!hasDepth(sequence)) return rgbd;
        if(r.integer(0, 1)) {
            rgbd->setDepthFrame(randomFrame(r, Type::RAW16, 16, 10, sequence + 9, t + 7us));
            return rgbd;
        }
        auto depth = std::make_shared<dai::EncodedFrame>();
        depth->setProfile(dai::EncodedFrame::Profile::JPEG).setSize(16, 10).setQuality(1).setBitrate(1).setLossless(false);
        depth->setFrameType(dai::EncodedFrame::FrameType::I);
        setCapture(r, *depth, sequence + 9, t + 7us);
        depth->setData(Bytes{7, 8, static_cast<uint8_t>(sequence)});
        rgbd->setDepthFrame(depth);
        return rgbd;
    }
    auto imu = std::make_shared<dai::IMUData>();
    setCapture(r, *imu, sequence, t);
    imu->packets.resize(2);
    return imu;
}
struct Received {
    Buffers messages;
    std::vector<Clock::time_point> times;
    std::atomic<size_t> count{0};
};
struct Stream {
    int kind;
    Buffers sent;
    std::shared_ptr<Received> got = std::make_shared<Received>();
};
struct Loop {
    std::vector<Stream> streams;
    int64_t strideSequence = 0;
    Clock::duration span{};
    Clock::time_point start;
};
Loop playThreePasses(Rand& r, const std::vector<int>& kinds, float fps) {
    TempDir dir;
    Loop loop;
    dai::Pipeline p(false);
    const auto offset = std::chrono::nanoseconds(r.integer(0, 1 << 30));
    for(size_t s = 0; s < kinds.size(); ++s) {
        Stream stream{kinds[s], {}};
        const int n = r.integer(1, 4);
        const int64_t numbered = r.integer(0, 1), start = r.integer(1, 100000);
        int64_t sequence = numbered * start;
        auto t = offset + std::chrono::nanoseconds(r.integer(0, 2'000'000));
        for(int i = 0; i < n; ++i) {
            stream.sent.push_back(message(r, stream.kind, sequence, t));
            sequence += r.integer(1, 3);
            const int steps = r.integer(0, 2), step = r.integer(1, 4'000'000);
            const int gap = steps * step;
            t += std::chrono::nanoseconds(gap);
        }
        const auto name = dir / ("s" + std::to_string(s));
        dai::Node::Output* out;
        if(stream.kind % 3 == 0) {
            fs::create_directories(name);
            for(const auto& m : stream.sent) {
                const auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(m);
                const auto file = (name / ("cam_" + std::to_string(m->getSequenceNum()))).string();
                if(stream.kind == 0) frame->save(file + ".dai");
                if(stream.kind == 3) cv::imwrite(file + ".png", frame->getCvFrame());
            }
            if(stream.kind == 3) writeMcap(name / "cam.mcap", stream.sent);
            auto node = p.create<dai::node::ReplayVideo>();
            node->setReplayVideoFile(name).setFps(fps).setLoop(true);
            out = &node->out;
        } else {
            dai::utility::ByteRecorder file;
            const auto first = std::dynamic_pointer_cast<dai::ProtoSerializable>(stream.sent.front());
            file.init(name.string() + ".mcap", dai::RecordConfig::CompressionLevel::DEFAULT, "x", first->serializeSchema());
            for(const auto& m : stream.sent) file.write(std::dynamic_pointer_cast<dai::ProtoSerializable>(m)->serializeProto());
            file.close();
            auto node = p.create<dai::node::ReplayMetadataOnly>();
            node->setReplayFile(name.string() + ".mcap").setFps(fps).setLoop(true);
            out = &node->out;
        }
        out->createOutputQueue(1, false)->addCallback([got = stream.got, n](const std::shared_ptr<dai::ADatatype>& m) {
            if(got->count == 3 * static_cast<size_t>(n)) return;
            got->times.push_back(Clock::now());
            got->messages.push_back(std::dynamic_pointer_cast<dai::Buffer>(m));
            ++got->count;
        });
        const auto recorded = stream.sent.back()->getTimestampDevice() - stream.sent.front()->getTimestampDevice();
        const auto interval = [](double rate) { return Clock::duration(static_cast<int64_t>(1e9 / rate)); };
        const auto last = fps > 0 ? interval(static_cast<double>(fps)) : n > 1 && recorded > 0ns ? recorded / (n - 1) : interval(30);
        loop.span = std::max(loop.span, recorded + last);
        loop.strideSequence = std::max(loop.strideSequence, stream.sent.back()->getSequenceNum() - stream.sent.front()->getSequenceNum() + 1);
        loop.streams.push_back(stream);
    }
    loop.start = Clock::now();
    p.start();
    const bool done =
        soon([&] { return std::all_of(loop.streams.begin(), loop.streams.end(), [](const Stream& s) { return s.got->count == 3 * s.sent.size(); }); });
    p.stop();
    p.wait();
    REQUIRE(done);
    return loop;
}

struct Source {
    std::shared_ptr<dai::ThreadedNode> node;
    dai::Node::Output* out;
    std::function<void(bool, bool)> set;
    int count;
    bool votes;
};
template <typename Replay>
Source source(dai::Pipeline& p, const fs::path& path, int count) {
    auto node = p.create<Replay>();
    node->setSource(path).setFps(1000);
    return {node, &node->out, [n = node.get()](bool loop, bool stop) { n->setLoop(loop).setStopPipelineAtEnd(stop); }, count, false};
}
Source makeSource(Rand& r, const fs::path& folder, dai::Pipeline& p, bool messages) {
    const int count = r.integer(1, 12);
    fs::create_directories(folder);
    Frames frames;
    for(int i = 0; i < count; ++i) frames.push_back(randomFrame(r, Type::GRAY8, 16, 10, i, i * 3ms));
    if(messages) {
        writeMcap(folder / "cam.mcap", frames);
        return source<dai::node::ReplayMetadataOnly>(p, folder / "cam.mcap", count);
    }
    for(int i = 0; i < count; ++i) frames[static_cast<size_t>(i)]->save(folder / ("cam_" + std::to_string(i) + ".dai"));
    return source<dai::node::ReplayVideo>(p, folder, count);
}
}  // namespace

TEST_CASE("a looped replay repeats all streams on one time line") {
    const auto kinds = GENERATE(std::vector<int>{0}, std::vector<int>{1}, std::vector<int>{2}, std::vector<int>{0, 1, 2}, std::vector<int>{1, 3, 0});
    Rand r(seeds(1) + static_cast<unsigned>(kinds.size() * 10 + static_cast<size_t>(kinds[0])));
    const float fps = std::vector<float>{0.f, 200.f, 999.95f}[(kinds.size() + static_cast<size_t>(kinds[0])) % 3];
    CAPTURE(kinds, fps);
    const auto loop = playThreePasses(r, kinds, fps);
    for(const auto& s : loop.streams)
        for(size_t i = 0; i < s.got->messages.size(); ++i) {
            const int64_t pass = static_cast<int64_t>(i / s.sent.size());
            const auto &sent = *s.sent[i % s.sent.size()], &got = *s.got->messages[i];
            CAPTURE(s.kind, i, pass);
            CHECK(stampOf(got) == stampOf(sent, pass * loop.strideSequence, pass * loop.span));
            CHECK(s.got->times[i] >= loop.start + pass * loop.span);
            if(s.kind != 1) continue;
            const auto &a = dynamic_cast<const dai::RGBDData&>(sent), &b = dynamic_cast<const dai::RGBDData&>(got);
            dai::RGBDData stored;
            stored.deserializeProto(a.serializeProto());
            if(pass == 0) CHECK(b.serializeProto() == stored.serializeProto());
            const auto inner = [](const auto& frame, int64_t dSequence = 0, Clock::duration d = {}) {
                REQUIRE(frame.has_value());
                return std::visit([&](const auto& f) { return stampOf(*f, dSequence, d); }, *frame);
            };
            CHECK(inner(b.getRGBFrame()) == inner(a.getRGBFrame(), pass * loop.strideSequence, pass * loop.span));
            CHECK(b.getDepthFrame().has_value() == hasDepth(sent.getSequenceNum()));
            if(!hasDepth(sent.getSequenceNum())) continue;
            CHECK(inner(b.getDepthFrame()) == inner(a.getDepthFrame(), pass * loop.strideSequence, pass * loop.span));
        }
}
TEST_CASE("setFps() sets the time between two messages of each source") {
    const bool images = GENERATE(true, false), recorded = !images;
    CAPTURE(images, recorded);
    TempDir dir;
    Rand r(1);
    Frames sent;
    for(int i = 0; i < 4; ++i) sent.push_back(randomFrame(r, Type::GRAY8, 16, 10, i, 1s + i * 1ms));
    fs::create_directories(dir / "in");
    if(recorded) writeMcap(dir / "in/cam.mcap", sent);
    std::vector<Clock::time_point> times;
    dai::Pipeline p(false);
    dai::Node::Output* out;
    if(images) {
        for(size_t i = 0; i < 4; ++i) cv::imwrite((dir / ("in/cam_" + std::to_string(i) + ".png")).string(), sent[i]->getCvFrame());
        auto node = p.create<dai::node::ReplayVideo>();
        node->setReplayVideoFile(dir / "in").setFps(25).setLoop(false);
        out = &node->out;
    } else {
        auto node = p.create<dai::node::ReplayMetadataOnly>();
        node->setReplayFile(dir / "in/cam.mcap").setFps(25).setLoop(false);
        out = &node->out;
    }
    out->createOutputQueue(1, false)->addCallback([&](const std::shared_ptr<dai::ADatatype>&) { times.push_back(Clock::now()); });
    p.start();
    p.wait();
    REQUIRE(times.size() == 4);
    CHECK(times[3] - times[0] >= 3 * 40ms);
}

TEST_CASE("a pipeline stops by itself after each replay that shall stop it has sent and recorded its last frame") {
    const unsigned seed = seeds(4);
    Rand r(seed);
    TempDir dir;
    dai::Pipeline p(false);
    std::vector<Source> all;
    for(int s = seed < 2 ? 1 : r.integer(1, 3) - 1; s >= 0; --s) {
        const bool messages = r.integer(0, 1) != 0, second = all.size() == 1;
        const bool loop = (second && seed == 0) || (!all.empty() && seed > 1 && r.integer(0, 3) == 0);
        const bool stop = all.empty() || (second && seed == 1 ? false : r.integer(0, 3) != 0);
        all.push_back(makeSource(r, dir / ("in" + std::to_string(s)), p, messages));
        all.back().set(loop, stop);
        all.back().votes = stop && !loop;
    }
    std::vector<std::shared_ptr<Frames>> got;
    for(const auto& s : all) got.push_back(collect<dai::ImgFrame>(*s.out));
    auto recorder = p.create<dai::node::RecordVideo>();
    recorder->setOutputDirectory(dir / "out").setRecordingName("rec").setFormat(dai::RecordFormat::RAW_FRAMES);
    recorder->input.setBlocking(true);
    all[0].out->link(recorder->input);
    CHECK_FALSE(all[0].node->isRunning());
    p.start();
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    for(size_t s = 0; s < all.size(); ++s) {
        CAPTURE(s, all[s].votes);
        CHECK_FALSE(all[s].node->isRunning());
        if(all[s].votes) CHECK(static_cast<int>(got[s]->size()) == all[s].count);
        for(size_t i = 0; i < std::min(got[s]->size(), static_cast<size_t>(all[s].count)); ++i)
            CHECK(got[s]->at(i)->getSequenceNum() == static_cast<int64_t>(i));
    }
    REQUIRE(recorder->getStatus().has_value());
    CHECK(recorder->getStatus()->frameCount == all[0].count);
    CHECK(std::distance(fs::directory_iterator(dir / "out/rec/frames"), fs::directory_iterator()) == all[0].count);
}
TEST_CASE("a pipeline runs on after a replay that shall not stop it") {
    const auto setting = GENERATE(std::make_pair(true, true), std::make_pair(false, false));
    const bool messages = setting.second;
    Rand r(1);
    TempDir dir;
    std::atomic<int> count{0}, ticks{0};
    dai::Pipeline p(false);
    auto once = makeSource(r, dir / "a", p, messages), clock = makeSource(r, dir / "b", p, !messages);
    once.set(setting.first, setting.second);
    clock.set(true, true);
    once.out->createOutputQueue(1, false)->addCallback([&](const std::shared_ptr<dai::ADatatype>&) { ++count; });
    clock.out->createOutputQueue(1, false)->addCallback([&](const std::shared_ptr<dai::ADatatype>&) { ++ticks; });
    p.start();
    const int expected = setting.first ? 2 * once.count + 1 : once.count;
    REQUIRE(soon([&] { return count >= expected; }));
    const int after = ticks;
    CHECK(soon([&] { return ticks > after + 2 * clock.count; }));
    CHECK(p.isRunning());
    if(!setting.first) CHECK(count == once.count);
    p.stop();
    p.wait();
}
TEST_CASE("a closed output counts as the end of its replay") {
    Rand r(3);
    TempDir dir;
    dai::Pipeline p(false);
    auto first = makeSource(r, dir / "a", p, false), other = makeSource(r, dir / "b", p, true);
    first.set(false, true);
    other.set(false, true);
    auto queue = first.out->createOutputQueue(1, true);
    const auto got = collect<dai::ImgFrame>(*other.out);
    p.start();
    queue->close();
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    CHECK(static_cast<int>(got->size()) == other.count);
}
