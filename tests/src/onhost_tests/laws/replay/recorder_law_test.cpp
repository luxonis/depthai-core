#include <deque>
#include <mutex>
#include <opencv2/videoio.hpp>
#include <set>

#include "depthai/schemas/ImgFrame.pb.h"
#include "mcap/mcap.hpp"
#include "replay_law.hpp"

namespace {
using State = dai::RecordStatus::State;
using dai::RecordControl;
using dai::RecordFormat;

struct Frame {
    int64_t sequence;
    uint64_t bytes;
    bool key;
    bool parameterSets;
};
struct Status {
    State state;
    int segment, frames;
    int64_t first, last;
    int skipped;
    bool operator==(const Status& o) const {
        return std::tie(state, segment, frames, first, last, skipped) == std::tie(o.state, o.segment, o.frames, o.first, o.last, o.skipped);
    }
    friend std::ostream& operator<<(std::ostream& s, const Status& x) {
        return s << static_cast<int>(x.state) << " " << x.segment << " frames " << x.frames << " " << x.first << ".." << x.last << " skipped " << x.skipped;
    }
};
struct Model {
    int preFrames;
    uint64_t preBytes;
    bool h264;
    std::deque<Frame> idle;
    std::vector<Status> statuses;
    std::vector<std::vector<int64_t>> segments;
    bool recording = false, started = false;
    int maxFrames = -1, maxKb = -1, skipped = 0;
    uint64_t written = 0;

    static uint64_t bytes(const std::deque<Frame>& q) {
        uint64_t sum = 0;
        for(const auto& f : q) sum += f.bytes;
        return sum;
    }
    void frame(const Frame& f) {
        if(recording) {
            write(f);
        } else if(preFrames > 0) {
            while(!idle.empty() && (static_cast<int>(idle.size()) >= preFrames || bytes(idle) + f.bytes > preBytes)) idle.pop_front();
            if(f.bytes <= preBytes) idle.push_back(f);
        }
    }
    void write(const Frame& f) {
        if(h264 && !started && !f.key) {
            ++skipped;
            return;
        }
        started = true;
        auto& s = segments.back();
        if(!s.empty() && f.sequence > s.back() + 1) skipped += static_cast<int>(f.sequence - s.back() - 1);
        s.push_back(f.sequence);
        written += f.bytes;
        if((maxFrames > 0 && static_cast<int>(s.size()) >= maxFrames) || (maxKb > 0 && written >= 1024 * static_cast<uint64_t>(maxKb))) stop();
    }
    void start(int frames, int kb) {
        if(recording || frames == 0 || kb == 0) return;
        statuses.push_back({State::STARTED, static_cast<int>(segments.size()), 0, -1, -1, 0});
        segments.emplace_back();
        recording = true;
        started = false;
        maxFrames = frames, maxKb = kb, skipped = 0, written = 0;
        while(frames > 0 && static_cast<int>(idle.size()) > frames) idle.pop_front();
        while(kb > 0 && idle.size() > 1 && bytes(idle) > 1024 * static_cast<uint64_t>(kb)) idle.pop_front();
        for(const auto& f : std::exchange(idle, {})) frame(f);
    }
    void stop() {
        if(!recording) return;
        recording = false;
        const auto& s = segments.back();
        statuses.push_back({State::STOPPED,
                            static_cast<int>(segments.size()) - 1,
                            static_cast<int>(s.size()),
                            s.empty() ? -1 : s.front(),
                            s.empty() ? -1 : s.back(),
                            skipped});
    }
};
std::shared_ptr<dai::Buffer> messageOf(const Frame& f, RecordFormat format, bool h264) {
    Clock::time_point t(1s + (f.sequence & 0xFFFF) * 100ms);
    if(h264) {
        auto e = std::make_shared<dai::EncodedFrame>();
        Bytes data = {0, 0, 0, 1, 0x67, 0x42, 0, 0x1e, 0, 0, 0, 1, 0x68, 0xce, 0, 0, 0, 1};
        if(!f.parameterSets) data = {0, 0, 0, 1};
        data.push_back(f.key ? 0x65 : 0x41);
        data.resize(f.bytes, 0x9a);
        e->setProfile(dai::EncodedFrame::Profile::AVC).setSize(64, 48);
        e->setData(std::move(data));
        e->setSequenceNum(f.sequence);
        e->setTimestampDevice(t);
        return e;
    }
    auto i = std::make_shared<dai::ImgFrame>();
    const bool video = format == RecordFormat::VIDEO;
    i->setType(video ? Type::BGR888i : Type::GRAY8).setSize(video ? 16 : 32, static_cast<unsigned>(video ? f.bytes / 48 : f.bytes / 32));
    i->setData(Bytes(f.bytes, static_cast<uint8_t>(f.sequence)));
    i->setSequenceNum(f.sequence);
    i->setTimestampDevice(t);
    return i;
}
std::vector<int64_t> sequencesIn(const fs::path& file) {
    mcap::McapReader reader;
    REQUIRE(reader.open(file.string()).ok());
    std::vector<int64_t> all;
    for(const auto& view : reader.readMessages()) {
        dai::proto::img_frame::ImgFrame frame;
        REQUIRE(frame.ParseFromArray(view.message.data, static_cast<int>(view.message.dataSize)));
        all.push_back(frame.sequencenum());
    }
    return all;
}
void checkMp4(const fs::path& file, size_t messages) {
    const auto bytes = fileBytes(file);
    const std::string data(bytes.begin(), bytes.end());
    const Bytes box = {'a', 'v', 'c', 'C', 1, 0x42, 0, 0x1e, 0xff, 0xe1, 0, 4, 0x67, 0x42, 0, 0x1e, 1, 0, 2, 0x68, 0xce};
    CHECK(data.find(std::string(box.begin(), box.end())) != std::string::npos);
    const auto at = data.find("stsz");
    REQUIRE(at != std::string::npos);
    size_t samples = 0;
    for(size_t i = 12; i < 16; ++i) samples = samples << 8 | static_cast<uint8_t>(data.at(at + i));
    CHECK(samples == messages);
}

void checkWalk(unsigned seed, unsigned formatIndex) {
    const auto format = formatIndex == 0 ? RecordFormat::RAW_FRAMES : RecordFormat::VIDEO;
    const bool h264 = formatIndex == 2;
    Rand r(seed);
    const unsigned setup = (3 * seed + formatIndex + fromEnvironment("LAW_SHIFT", 0)) % 4;
    const unsigned firstLimit = std::vector<unsigned>{0, 5, 1}[formatIndex] + seed;
    const bool wait = setup != 3, rate = format == RecordFormat::RAW_FRAMES || r.integer(0, 2);
    const int preFrames = std::vector<int>{0, 3, 8, 1}[setup];
    const uint64_t frameBytes = h264 ? 64 : format == RecordFormat::VIDEO ? 384 : 256;
    Model model{preFrames, setup == 1 ? static_cast<uint64_t>(preFrames) * frameBytes : 1u << 28, h264};
    TempDir dir;
    std::vector<dai::RecordStatus> got;
    std::vector<std::shared_ptr<dai::Buffer>> burst;
    std::atomic<size_t> count{0};
    std::atomic<bool> last{false}, openAtStop{false};
    dai::Pipeline p(false);
    auto node = p.create<dai::node::RecordVideo>();
    node->setOutputDirectory(dir.path).setRecordingName("rec").setStreamName("cam").setFormat(format).setWaitForTrigger(wait);
    node->setPreTriggerFrames(preFrames).setMaxPreTriggerBytes(model.preBytes);
    if(rate) node->setFps(10);
    node->input.setBlocking(true);
    const auto isOpen = [marker = dir / "rec/.dai_closed_cam"] {
        std::string text;
        std::ifstream(marker, std::ios::binary) >> text;
        return text == "open";
    };
    node->status.createOutputQueue(1, false)->addCallback([&, recorder = node.get()](const std::shared_ptr<dai::ADatatype>& m) {
        got.push_back(*std::dynamic_pointer_cast<dai::RecordStatus>(m));
        if(got.back().state == State::STARTED)
            for(const auto& f : std::exchange(burst, {})) recorder->input.send(f);
        else if(isOpen())
            openAtStop = true;
        ++count;
        if(last) soon([&] { return !recorder->isRunning(); });
    });
    p.start();
    const auto settle = [&] {
        REQUIRE(soon([&] { return node->input.getSize() == 0 && node->inputControl.getSize() == 0 && count >= model.statuses.size(); }));
        REQUIRE(soon([&] { return isOpen() == (model.recording || model.segments.empty()); }));
    };
    const auto control = [&](const std::shared_ptr<RecordControl>& c) {
        node->inputControl.send(c);
        if(c->command == RecordControl::Command::STOP)
            model.stop();
        else
            model.start(c->maxFrames, c->maxSizeKb);
    };
    if(!wait) model.start(-1, -1);
    int64_t sequence = 1'000'000;
    const auto nextFrame = [&](int step) {
        if(r.integer(0, 19) == 0)
            sequence = (sequence / 10000 - 1) * 10000;
        else
            sequence += r.integer(0, 3) ? 1 : r.integer(2, 5);
        const bool fixed = step < 4 || (format == RecordFormat::VIDEO && !h264);
        const uint64_t bytes = fixed ? frameBytes : std::vector<uint64_t>{frameBytes, 3 * frameBytes, 1023, 1025}[static_cast<size_t>(r.integer(0, 3))];
        const bool key = step < 4 ? step == 2 : r.integer(0, 2) == 0;
        return Frame{sequence, bytes, key, step == (setup == 1 ? 2 : 1)};
    };
    const auto startWithBurst = [&](int maxFrames, int maxKb) {
        std::vector<Frame> frames;
        burst.clear();
        for(int i = r.integer(0, 3); i > 0; --i) {
            frames.push_back(nextFrame(4));
            burst.push_back(messageOf(frames.back(), format, h264));
        }
        const auto segments = model.segments.size();
        control(RecordControl::start(maxFrames, std::chrono::milliseconds(-1), maxKb));
        if(model.segments.size() == segments) return;
        for(const auto& f : frames) model.frame(f);
    };
    const std::vector<std::pair<int, int>> limits = {{-1, 1}, {3, -1}, {-1, 1}, {-1, -1}, {0, -1}, {-1, 2}, {1, 2}, {-1, 0}};
    unsigned starts = 0;
    for(int step = 0; step < 10; ++step) {
        const int what = step < 4 ? 0 : step == 4 ? 13 : r.integer(0, 19);
        if(what < 13) {
            const auto f = nextFrame(step);
            node->input.send(messageOf(f, format, h264));
            model.frame(f);
            continue;
        }
        settle();
        if(what < 17) {
            const auto limit = limits[(starts++ + firstLimit) % 8];
            startWithBurst(limit.first, rate ? limit.second : -1);
        } else if(what < 19) {
            control(RecordControl::stop());
        } else {
            burst.clear();
            for(int i = r.integer(2, 4); i > 0; --i) control(r.integer(0, 1) ? RecordControl::start() : RecordControl::stop());
        }
        settle();
    }
    settle();
    control(RecordControl::stop());
    settle();
    last = true;
    const auto segments = model.statuses.size();
    startWithBurst(-1, -1);
    REQUIRE(soon([&] { return count > segments; }));
    p.stop();
    p.wait();
    model.stop();

    CHECK_FALSE(openAtStop);
    REQUIRE(model.statuses.size() >= 2);
    REQUIRE(node->getStatus().has_value());
    if(got.size() < model.statuses.size()) got.push_back(*node->getStatus());
    CHECK(node->getStatus()->getSequenceNum() == static_cast<int64_t>(model.statuses.size()) - 1);
    REQUIRE(got.size() == model.statuses.size());
    for(size_t i = 0; i < got.size(); ++i) {
        CHECK(Status{got[i].state, got[i].segment, got[i].frameCount, got[i].firstSequenceNum, got[i].lastSequenceNum, got[i].skippedFrames}
              == model.statuses[i]);
        CHECK(got[i].getSequenceNum() == static_cast<int64_t>(i));
        CHECK(got[i].path == (dir / "rec").string());
        CHECK((i == 0 || got[i].getTimestamp() >= got[i - 1].getTimestamp()));
        CHECK(got[i].getTimestampDevice() == got[i].getTimestamp());
    }
    std::set<std::string> files, want;
    if(fs::exists(dir / "rec"))
        for(const auto& e : fs::recursive_directory_iterator(dir / "rec"))
            if(e.is_regular_file()) files.insert(e.path().filename().string());
    for(size_t s = 0; s < model.segments.size(); ++s) {
        const auto name = "cam" + (s ? "_s" + std::to_string(s) : "");
        if(model.segments[s].empty()) continue;
        if(format == RecordFormat::RAW_FRAMES) {
            for(auto n : model.segments[s]) want.insert("cam_" + std::string(n < 10'000'000 ? 1 + (n < 1'000'000) : 0, '0') + std::to_string(n) + ".dai");
            continue;
        }
        want.insert({name + ".mcap", name + (h264 ? ".mp4" : ".avi")});
        CHECK(sequencesIn(dir / ("rec/" + name + ".mcap")) == model.segments[s]);
        if(h264) {
            checkMp4(dir / ("rec/" + name + ".mp4"), model.segments[s].size());
            continue;
        }
        cv::VideoCapture video((dir / ("rec/" + name + ".avi")).string());
        cv::Mat image;
        size_t images = 0;
        while(video.read(image)) ++images;
        CHECK(images == model.segments[s].size());
    }
    CHECK(files == want);
}
}  // namespace

TEST_CASE("the raw frame recorder writes and reports what its documentation says") {
    checkWalk(seeds(2), 0);
}
TEST_CASE("the video recorder writes and reports what its documentation says") {
    checkWalk(seeds(1), 1);
}
TEST_CASE("the H.264 recorder writes and reports what its documentation says") {
    checkWalk(seeds(1), 2);
}

namespace {
struct Statuses {
    std::mutex mutex;
    std::vector<dai::RecordStatus> all;
    std::atomic<size_t> count{0};
    void follow(dai::node::RecordVideo& node, const std::function<void(const dai::RecordStatus&)>& then = {}) {
        node.status.createOutputQueue(1, false)->addCallback([this, then](const std::shared_ptr<dai::ADatatype>& m) {
            const auto status = *std::dynamic_pointer_cast<dai::RecordStatus>(m);
            {
                std::lock_guard<std::mutex> lock(mutex);
                all.push_back(status);
            }
            if(then) then(status);
            ++count;
        });
    }
};
std::shared_ptr<dai::node::RecordVideo> rawRecorder(dai::Pipeline& p, const TempDir& dir, const std::string& stream, bool trigger, int preFrames) {
    auto node = p.create<dai::node::RecordVideo>();
    node->setOutputDirectory(dir.path).setRecordingName("rec").setStreamName(stream).setFormat(RecordFormat::RAW_FRAMES).setFps(10);
    node->setWaitForTrigger(trigger).setPreTriggerFrames(preFrames);
    node->input.setBlocking(true);
    return node;
}
size_t filesIn(const fs::path& folder) {
    size_t n = 0;
    if(fs::exists(folder))
        for(const auto& e : fs::directory_iterator(folder)) n += e.is_regular_file();
    return n;
}
}  // namespace

TEST_CASE("a START with a size limit keeps the newest pre-trigger frames that fit, and stops at the limit") {
    TempDir dir;
    Statuses statuses;
    dai::Pipeline p(false);
    auto node = rawRecorder(p, dir, "cam", true, 8);
    statuses.follow(*node);
    p.start();
    for(int64_t n = 1; n <= 5; ++n) node->input.send(messageOf({n, 256, true, true}, RecordFormat::RAW_FRAMES, false));
    REQUIRE(soon([&] { return node->input.getSize() == 0; }));
    node->inputControl.send(RecordControl::start(-1, std::chrono::milliseconds(-1), 1));
    REQUIRE(soon([&] { return statuses.count >= 2; }));
    p.stop();
    p.wait();
    REQUIRE(statuses.all.size() == 2);
    const auto& stopped = statuses.all[1];
    CHECK(stopped.state == State::STOPPED);
    CHECK((stopped.frameCount == 4 && stopped.firstSequenceNum == 2 && stopped.lastSequenceNum == 5));
    CHECK(filesIn(dir / "rec/cam") == 4);
}
TEST_CASE("a STOP and a START from the STARTED status keep all pre-trigger frames in the first segment") {
    TempDir dir;
    Statuses statuses;
    dai::Pipeline p(false);
    auto node = rawRecorder(p, dir, "cam", true, 8);
    statuses.follow(*node, [recorder = node.get(), &statuses](const dai::RecordStatus& status) {
        if(status.state != State::STARTED || statuses.count > 0) return;
        recorder->inputControl.send(RecordControl::stop());
        recorder->inputControl.send(RecordControl::start());
    });
    p.start();
    for(int64_t n = 1; n <= 8; ++n) node->input.send(messageOf({n, 256, true, true}, RecordFormat::RAW_FRAMES, false));
    REQUIRE(soon([&] { return node->input.getSize() == 0; }));
    node->inputControl.send(RecordControl::start());
    REQUIRE(soon([&] { return statuses.count >= 3; }));
    node->input.send(messageOf({9, 256, true, true}, RecordFormat::RAW_FRAMES, false));
    REQUIRE(soon([&] { return node->input.getSize() == 0 && filesIn(dir / "rec/cam") == 9; }));
    p.stop();
    p.wait();
    REQUIRE(statuses.all.size() >= 3);
    CHECK((statuses.all[1].state == State::STOPPED && statuses.all[1].frameCount == 8 && statuses.all[1].lastSequenceNum == 8));
    REQUIRE(node->getStatus().has_value());
    CHECK((node->getStatus()->segment == 1 && node->getStatus()->frameCount == 1 && node->getStatus()->firstSequenceNum == 9));
}
TEST_CASE("a raw recording fails at a repeated sequence number and keeps the frames before it") {
    TempDir dir;
    dai::Pipeline p(false);
    auto node = rawRecorder(p, dir, "cam", false, 0);
    p.start();
    for(const int64_t n : {0, 1, 1}) node->input.send(messageOf({n, 256, true, true}, RecordFormat::RAW_FRAMES, false));
    REQUIRE(soon([&] { return !p.isRunning(); }));
    p.wait();
    REQUIRE(node->getStatus().has_value());
    const auto status = *node->getStatus();
    CHECK((status.state == State::FAILED && status.frameCount == 2 && status.firstSequenceNum == 0 && status.lastSequenceNum == 1));
    CHECK(filesIn(dir / "rec/cam") == 2);
}
TEST_CASE("two recorders with one recording name write one folder for each stream") {
    TempDir dir;
    dai::Pipeline p(false);
    auto left = rawRecorder(p, dir, "left", false, 0), right = rawRecorder(p, dir, "right", false, 0);
    p.start();
    for(const int64_t n : {0, 1}) {
        left->input.send(messageOf({n, 256, true, true}, RecordFormat::RAW_FRAMES, false));
        right->input.send(messageOf({n, 256, true, true}, RecordFormat::RAW_FRAMES, false));
    }
    REQUIRE(soon([&] { return filesIn(dir / "rec/left") == 2 && filesIn(dir / "rec/right") == 2; }));
    p.stop();
    p.wait();
    for(const auto& node : {left, right}) {
        REQUIRE(node->getStatus().has_value());
        CHECK((node->getStatus()->state == State::STOPPED && node->getStatus()->frameCount == 2 && node->getStatus()->skippedFrames == 0));
    }
    CHECK(std::distance(fs::directory_iterator(dir / "rec"), fs::directory_iterator()) == 2);
}

TEST_CASE("a recording name and a stream name have only letters, digits, '.', '_' and '-'") {
    TempDir dir;
    const std::string allowed = "AZaz09._-";
    const auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(messageOf({1, 384, true, true}, RecordFormat::VIDEO, false));
    const auto status = record(dir.path, Frames{frame}, [&](auto& node) { node.setRecordingName(allowed).setStreamName(allowed); });
    CHECK(status.path == (dir / allowed).string());
    CHECK(fs::exists(dir / allowed / (allowed + ".mcap")));
    for(const char outside : std::string("@[`{/:,^")) {
        const std::string name = std::string("rec") + outside;
        CAPTURE(name);
        for(const bool stream : {false, true}) {
            dai::Pipeline p(false);
            auto node = p.create<dai::node::RecordVideo>();
            node->setOutputDirectory(dir.path).setRecordingName(stream ? "rec" : name).setStreamName(stream ? name : "cam");
            CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring((stream ? "invalid streamName: " : "invalid recordingName: ") + name));
        }
    }
}
TEST_CASE("a recorder that gets no START leaves no folder and no status, and its name stays free") {
    TempDir dir;
    dai::Pipeline p(false);
    auto node = p.create<dai::node::RecordVideo>();
    node->setOutputDirectory(dir.path).setRecordingName("rec").setWaitForTrigger(true).setPreTriggerFrames(2);
    node->setFormat(GENERATE(RecordFormat::RAW_FRAMES, RecordFormat::VIDEO));
    p.start();
    node->input.send(messageOf({1, 384, true, true}, RecordFormat::VIDEO, false));
    node->inputControl.send(RecordControl::stop());
    REQUIRE(soon([&] { return node->input.getSize() == 0 && node->inputControl.getSize() == 0; }));
    p.stop();
    p.wait();
    CHECK_FALSE(node->getStatus().has_value());
    CHECK_FALSE(fs::exists(dir / "rec"));
    const auto frame = std::dynamic_pointer_cast<dai::ImgFrame>(messageOf({5, 384, true, true}, RecordFormat::VIDEO, false));
    CHECK(record(dir.path, Frames{frame}, [](auto&) {}).firstSequenceNum == 5);
}

TEST_CASE("a recorder warns one time for each reason that the documentation names") {
    TempDir dir;
    std::mutex mutex;
    std::vector<std::string> warnings;
    const LogCallback callback([&](const dai::LogMessage& m) {
        std::lock_guard<std::mutex> lock(mutex);
        if(m.level >= dai::LogLevel::WARN) warnings.push_back(m.payload);
    });
    using Change = std::function<void(dai::node::RecordVideo&)>;
    int runs = 0;
    const auto run = [&](const std::vector<Frame>& frames, bool h264, const Change& setup, const std::vector<std::string>& expected) {
        {
            std::lock_guard<std::mutex> lock(mutex);
            warnings.clear();
        }
        dai::Pipeline p(false);
        auto node = p.create<dai::node::RecordVideo>();
        node->setLogLevel(dai::LogLevel::WARN);
        node->setFps(10);
        setup(*node);
        node->input.setBlocking(true);
        const auto control = node->inputControl.createInputQueue();
        p.start();
        for(const auto& f : frames) node->input.send(messageOf(f, RecordFormat::RAW_FRAMES, h264));
        soon([&] { return node->input.getSize() == 0; });
        p.stop();
        p.wait();
        const auto matches = [&] {
            std::lock_guard<std::mutex> lock(mutex);
            return warnings.size() == expected.size() && std::equal(warnings.begin(), warnings.end(), expected.begin(), [](const auto& a, const auto& b) {
                       return a.find(b) != std::string::npos;
                   });
        };
        soon(matches, 500ms);
        std::lock_guard<std::mutex> lock(mutex);
        CAPTURE(warnings, expected);
        CHECK(warnings.size() == expected.size());
        for(size_t i = 0; i < std::min(warnings.size(), expected.size()); ++i) CHECK(warnings[i].find(expected[i]) != std::string::npos);
    };
    const Change raw = [&](auto& node) {
        node.setOutputDirectory(dir.path).setRecordingName("r" + std::to_string(runs++)).setStreamName("cam").setFormat(RecordFormat::RAW_FRAMES);
    };
    const auto frames = [](const std::vector<int64_t>& sequences, uint64_t bytes, bool key = true) {
        std::vector<Frame> all;
        for(const auto n : sequences) all.push_back({n, bytes, key, true});
        return all;
    };
    run(frames({1, 2}, 1000), false, [&](auto& node) { raw(node), node.setStreamFps(100000); }, {});
    run(frames({1, 2}, 1000), false, [&](auto& node) { raw(node), node.setStreamFps(100001); }, {"rate 100 MB/s"});
    run(frames({1, 2, 5, 3, 4, 9}, 320), false, raw, {"skipped 2 frames (2 -> 5)", "went back (5 -> 3)", "skipped 4 frames (4 -> 9)"});
    run(frames({1, 2}, 64), true, raw, {"H264 frames cannot be replayed"});
    run({{1, 320, true, true}, {2, 960, true, true}, {3, 960, true, true}},
        false,
        [&](auto& node) { raw(node), node.setWaitForTrigger(true).setPreTriggerFrames(2).setMaxPreTriggerBytes(1000); },
        {"pre-trigger buffer full"});
    run({{1, 64, false, true}, {2, 64, true, true}}, true, [&](auto& node) { raw(node), node.setFormat(RecordFormat::VIDEO); }, {"dropped 1 frames"});
    run({}, false, [&](auto& node) { raw(node), node.setTransferToHost(true); }, {"setTransferToHost ignored"});
    run({}, false, [&](auto& node) { raw(node), node.setKeepOnDevice(true); }, {"setKeepOnDevice ignored"});
    run({}, false, [&](auto& node) { node.setRecordVideoFile(dir / "v.avi").setOutputDirectory(dir.path); }, {"setOutputDirectory ignored"});
    run({}, false, [&](auto& node) { node.setRecordVideoFile(dir / "v.avi").setStreamName("cam"); }, {"setStreamName ignored"});
    run(frames({0, 1, 1}, 256), false, raw, {"went back (1 -> 1)", "Record file already exists", "Record file already exists"});
}
