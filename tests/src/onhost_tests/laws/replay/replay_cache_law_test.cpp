#include <opencv2/imgcodecs.hpp>
#include <set>

#include "replay_law.hpp"

namespace {
using Video = dai::node::ReplayVideo;

fs::path cacheDir() {
    return ownedReplayCache();
}
void freshCache() {
    std::error_code ignored;
    fs::remove_all(ownedReplayCache(), ignored);
    Video::setReplayCacheLimit(32ull << 30);
}

Frames randomFrames(Rand& r, Type type = Type::BGR888i) {
    Frames x;
    for(int i = 0; i < 3; ++i) {
        const int sequence = r.integer(0, 9) + 10 * i, ms = i * 100 + r.integer(0, 99);
        x.push_back(randomFrame(r, type, 18, 10, sequence, 1s + ms * 1ms));
    }
    return x;
}
void saveFrames(const fs::path& folder, const Frames& frames) {
    fs::create_directories(folder);
    for(const auto& f : frames) f->save(folder / ("cam_" + std::to_string(f->getSequenceNum()) + ".dai"));
}
void saveImages(const fs::path& folder, const Frames& frames) {
    fs::create_directories(folder);
    for(const auto& f : frames) cv::imwrite((folder / ("cam_" + std::to_string(f->getSequenceNum()) + ".png")).string(), f->getCvFrame());
}
Frames withOtherMetadata(Rand& r, const Frames& frames) {
    auto x = randomFrames(r);
    for(size_t i = 0; i < x.size(); ++i) x[i]->setSequenceNum(frames[i]->getSequenceNum());
    return x;
}
struct Run {
    fs::path source;
    Setup setup = [](auto&) {};
    std::function<void()> before = [] {};
};
void checkCached(const std::vector<Run>& runs) {
    for(const auto& run : runs) {
        run.before();
        const auto want = replay(run.source, run.setup);
        const auto got = replay(run.source, [&](auto& node) {
            run.setup(node);
            node.setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
        });
        REQUIRE(want.size() == 3);
        REQUIRE(got.size() == 3);
        for(size_t i = 0; i < 3; ++i) {
            CHECK(metadataDiff(*want[i], *got[i]) == "");
            CHECK(got[i]->getType() == want[i]->getType());
            CHECK(got[i]->getWidth() == want[i]->getWidth());
            CHECK(pixels(*got[i]) == pixels(*want[i]));
        }
    }
}
}  // namespace

TEST_CASE("a pre-decoded replay is equal to a streamed replay after each earlier run") {
    freshCache();
    Rand r(1);
    TempDir dir;
    const auto a = randomFrames(r);
    SECTION("a video with its metadata, in other types and sizes") {
        record(dir.path, a, [](auto&) {});
        const auto video = dir / "rec/cam.avi";
        const Run plain{video}, gray{video, [](auto& node) { node.setOutFrameType(Type::GRAY8); }}, resized{video, [](auto& node) { node.setSize(8, 20); }};
        checkCached({plain, gray, resized, plain});
    }
    SECTION("a video with two metadata files") {
        record(dir.path, a, [](auto&) {});
        writeMcap(dir / "a.mcap", a);
        writeMcap(dir / "b.mcap", withOtherMetadata(r, a));
        const Run first{dir / "rec/cam.avi", [&](auto& node) { node.setMetadataFile(dir / "a.mcap"); }},
            second{dir / "rec/cam.avi", [&](auto& node) { node.setMetadataFile(dir / "b.mcap"); }};
        checkCached({first, second, first});
    }
    SECTION("an image folder with a metadata file that changes") {
        saveImages(dir / "in", a);
        writeMcap(dir / "in/cam.mcap", a);
        const Run run{dir / "in"};
        checkCached({run, run, {dir / "in", run.setup, [&] { writeMcap(dir / "in/cam.mcap", withOtherMetadata(r, a)); }}});
    }
    SECTION("a folder of frames that changes") {
        saveFrames(dir / "in", a);
        const auto change = [&] {
            fs::remove_all(dir / "in");
            saveFrames(dir / "in", randomFrames(r));
        };
        checkCached({{dir / "in"}, {dir / "in", [](auto&) {}, change}});
    }
}

TEST_CASE("the cache entries of a replay are in use while it runs and stay after it only when they are persistent") {
    Rand r(1);
    freshCache();
    TempDir dir;
    saveFrames(dir / "in", randomFrames(r));
    const auto setting = GENERATE(values<std::optional<bool>>({std::nullopt, true, false}));
    const bool persistent = setting.value_or(true);
    dai::Pipeline p(false);
    auto node = p.create<Video>();
    node->setReplayVideoFile(dir / "in").setLoop(true).setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
    if(setting) node->setPersistentUpload(*setting);
    const auto bytesIn = [](const fs::path& folder) {
        uint64_t sum = 0;
        for(const auto& e : fs::directory_iterator(folder)) sum += e.file_size();
        return sum;
    };
    int old = 0;
    const auto entries = [&](bool inUse) {
        std::set<dai::ReplayCacheKind> kinds;
        const auto info = Video::getReplayCacheInfo();
        for(const auto& e : info.entries) {
            CHECK(e.inUse == inUse);
            CHECK(e.sourceHash == info.entries[0].sourceHash);
            CHECK(e.sizeBytes == (e.kind == dai::ReplayCacheKind::DECODED ? bytesIn(cacheDir() / e.key) : 0));
            kinds.insert(e.kind);
        }
        const std::set<dai::ReplayCacheKind> both = {dai::ReplayCacheKind::SOURCE, dai::ReplayCacheKind::DECODED};
        CHECK((kinds.empty() || kinds == both));
        return kinds.size();
    };
    for(int start : {1, 2}) {
        CAPTURE(persistent, start);
        p.start();
        CHECK(soon([] {
            const auto info = Video::getReplayCacheInfo().entries;
            return info.size() == 2 && info[0].inUse && info[1].inUse;
        }));
        CHECK(entries(true) == 2);
        for(const auto& e : fs::recursive_directory_iterator(cacheDir())) {
            if(e.path().extension() != ".dai") continue;
            old += e.last_write_time() < fs::file_time_type::clock::now() - 1h;
            fs::last_write_time(e.path(), e.last_write_time() - 2h);
        }
        p.stop();
        p.wait();
        CHECK(entries(false) == (persistent ? 2 : 0));
    }
    CHECK(old == (persistent ? 3 : 0));
    Video::clearReplayCache();
    CHECK(entries(false) == 0);
    Video::setReplayCacheLimit(100);
    CHECK(Video::getReplayCacheInfo().limitBytes == 100);
    dai::Pipeline limited(false);
    limited.create<Video>()->setReplayVideoFile(dir / "in").setDecodeMode(dai::ReplayDecodeMode::PRE_DECODE);
    CHECK_THROWS_WITH(limited.start(), Catch::Matchers::ContainsSubstring("limit 100 bytes"));
    freshCache();
}
