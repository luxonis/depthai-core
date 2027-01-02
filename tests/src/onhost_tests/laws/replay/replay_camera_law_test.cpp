#include <opencv2/imgcodecs.hpp>

#include "../../../ReplayArchiveFixture.hpp"
#include "../../../helpers/fake_camera.hpp"
#include "depthai/utility/Compression.hpp"
#include "replay_law.hpp"
#if defined(_MSC_VER)
    #pragma warning(disable : 4996)
#else
    #pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif

namespace {
using namespace dai::node;
using Json = nlohmann::json;
using Socket = dai::CameraBoardSocket;
using Size = std::pair<uint32_t, uint32_t>;
using Files = std::map<std::string, Bytes>;

struct CameraCache {
    std::map<std::string, Files> complete, open;
    std::map<std::string, std::map<std::string, uint64_t>> sizes;
    std::map<std::string, int> holds;
    uint64_t limit = 1ull << 40;
    int calls = 0, failAt = -1, writes = 0;
    bool failRelease = false;
    std::function<void()> onBegin = [] {};
    static std::string pathOf(const std::string& hash) {
        return "/cache/" + hash;
    }
    void step() {
        if(calls++ == failAt) throw std::runtime_error("the step fails");
    }
    Json begin(const std::string& hash, const std::map<std::string, uint64_t>& files) {
        step();
        const bool hit = complete.count(hash) > 0;
        uint64_t total = 0;
        for(const auto& f : files) total += f.second;
        if(hit) ++holds[hash];
        if(!hit) sizes[hash] = files, open[hash] = {};
        for(const auto& f : files)
            if(!hit) open[hash][f.first] = {};
        onBegin();
        return Json::array({hit, pathOf(hash), total});
    }
    explicit CameraCache(FakeCamera& camera) {
        for(const auto* name :
            {"replayCachePrepareFile", "replayCacheBeginDirectory", "replayCacheWriteStream", "replayCacheCommit", "replayCacheAbort", "replayCacheRelease"})
            camera.on(name, Json::array({false, "", 0}));
        camera.on("replayCachePrepareFile", [this](const Json& a) { return begin(a[0], {{"", a[1].get<uint64_t>()}}); });
        camera.on("replayCacheBeginDirectory", [this](const Json& a) { return begin(a[0], a[1].get<std::map<std::string, uint64_t>>()); });
        camera.on("replayCacheWriteStream", [this, &camera](const Json& a) {
            Bytes data;
            while(data.size() < a[3].get<size_t>()) {
                const auto part = camera.receive(a[4]);
                if(!part) throw std::runtime_error("the link is down");
                data.insert(data.end(), part->begin(), part->end());
            }
            ++writes;
            step();
            auto& file = open.at(a[0]).at(a[1]);
            if(file.size() != a[2].get<size_t>()) throw std::runtime_error("a part is missing");
            file.insert(file.end(), data.begin(), data.end());
            return Json();
        });
        camera.on("replayCacheCommit", [this](const Json& a) {
            step();
            for(const auto& file : open.at(a[0]))
                if(file.second.size() != sizes[a[0]].at(file.first)) throw std::runtime_error("the upload is not complete");
            complete[a[0]] = open.at(a[0]), open.erase(a[0].get<std::string>()), ++holds[a[0]];
            return Json();
        });
        camera.on("replayCacheAbort", [this](const Json& a) { return open.erase(a[0].get<std::string>()), Json(); });
        camera.on("replayCacheRelease", [this](const Json& a) {
            if(failRelease) throw std::runtime_error("the release fails");
            for(const std::string key : a[0]) --holds.at(key);
            return Json();
        });
        camera.on("replayCacheInfo", [this](const Json&) { return Json::array({limit, 0, Json::array()}); });
    }
    int held() const {
        int sum = 0;
        for(const auto& h : holds) sum += std::abs(h.second);
        return sum;
    }
};

std::string wayTo(dai::Pipeline& p, dai::Node::Id id) {
    for(const auto& c : p.getConnections())
        if(c.inputId == id) return " <- " + std::string(p.getNode(c.outputId)->getName()) + "." + c.outputName;
    return "";
}
dai::CameraFeatures sensor(Socket socket, const std::string& name, const std::vector<Size>& modes) {
    std::vector<std::pair<int, int>> sizes;
    for(auto m = modes.rbegin(); m != modes.rend(); ++m) sizes.emplace_back(static_cast<int>(m->first), static_cast<int>(m->second));
    auto f = FakeCamera::sensor(socket, dai::CameraSensorType::COLOR, sizes);
    f.sensorName = name;
    return f;
}
const std::vector<Size> smallSensor = {{640, 400}, {1280, 800}};

const std::string aName = "CameraCAM_A", bName = "CameraCAM_B";
struct Media {
    int kind;
    Size size;
    double fps;
    std::vector<std::string> files;
};
Media makeMedia(Rand& r, const TempDir& scratch, const fs::path& root, const std::string& name, std::optional<float> configured) {
    const int kind = r.integer(0, 4), w = 2 * r.integer(8, 20), h = 2 * r.integer(5, 20);
    Media m{kind, {static_cast<uint32_t>(w), static_cast<uint32_t>(h)}, static_cast<double>(configured.value_or(30.f)), {}};
    const int n = r.integer(1, 3), step = r.integer(1, 2) * 20;
    Frames frames;
    for(int i = 0; i < n; ++i) frames.push_back(randomFrame(r, Type::GRAY8, w, h, i + 1, 1s + i * step * 1ms));
    if(m.kind < 2) {
        m.fps = r.integer(0, 1) ? 30 : 15;
        record(scratch / name, frames, [&](auto& node) { node.setStreamFps(static_cast<float>(m.fps)); });
        fs::copy_file(scratch / name / "rec/cam.avi", root / (name + ".avi"));
        m.files = {name + ".avi"};
    }
    if(m.kind == 2 || m.kind == 3) fs::create_directories(root / name);
    if(m.kind == 2 && !configured && n > 1) m.fps = 1000. / step;
    for(const auto& f : frames) {
        const auto file = name + "/x_" + std::to_string(f->getSequenceNum());
        if(m.kind == 2) f->save(root / (file + ".dai")), m.files.push_back(file + ".dai");
        if(m.kind == 3) cv::imwrite((root / (file + ".png")).string(), f->getCvFrame()), m.files.push_back(file + ".png");
    }
    if(m.kind == 1 || m.kind == 4) writeMcap(root / (name + ".mcap"), frames), m.files.push_back(name + ".mcap");
    return m;
}
std::map<std::string, Bytes> visibleFiles(const fs::path& root) {
    std::map<std::string, Bytes> files;
    for(const auto& f : fs::recursive_directory_iterator(root)) {
        const auto name = fs::relative(f.path(), root).generic_string();
        if(f.is_regular_file() && name.find("/.") == std::string::npos && name[0] != '.') files[name] = fileBytes(f.path());
    }
    return files;
}
fs::path pack(const fs::path& root, const fs::path& tar) {
    std::vector<replaytest::Member> members = {{"./outer", {}, true, ""}};
    for(const auto& f : fs::recursive_directory_iterator(root))
        if(f.is_regular_file()) members.push_back({"./" + fs::relative(f.path(), root).generic_string(), fileBytes(f.path()), false, ""});
    replaytest::writeArchive(tar, members);
    return tar;
}
template <typename Replay>
void checkPlace(XLinkPlatform_t platform, const std::string& path, int mode) {
    const bool rvc4 = platform == X_LINK_RVC4;
    CAPTURE(rvc4, path, mode);
    FakeCamera camera(platform);
    CameraCache cache(camera);
    camera.on("replayCacheSourceSize", Json::array({640, 400, 25.0}));
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    auto node = p.create<Replay>();
    node->setSource(path, dai::ReplaySourceLocation::DEVICE);
    if(mode > 0) node->setRunOnHost(mode == 1);
    CHECK(node->runOnHost() == (mode == 1 || (mode == 0 && !rvc4)));
    auto want = node->properties;
    const std::string error = mode == 2 && !rvc4  ? "is not supported without an RVC4 device"
                              : node->runOnHost() ? "DEVICE source cannot run on the host"
                              : path[0] != '/'    ? "path must be absolute"
                                                  : "";
    if(!error.empty()) {
        CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring(error));
        return;
    }
    p.start();
    want.resolvedPath = path, want.resolvedOnHost = false;
    if constexpr(std::is_same_v<Replay, ReplayVideo>) want.resolvedWidth = 640, want.resolvedHeight = 400, want.resolvedFps = 25;
    CHECK(Json(node->properties) == Json(want));
    CHECK(cache.calls == 0);
    CHECK(node->isRunning());
    p.stop();
    CHECK_FALSE(node->isRunning());
}
}  // namespace

TEST_CASE("a replay on the camera uploads its source one time, and its properties name the copy") {
    TempDir dir;
    Rand r(1);
    const auto file = [&](const std::string& name) { return dir / name; };
    const auto a = writeFile(r, file("a.avi"), (1 << 20) + 5), am = writeFile(r, file("a.mcap"), 300), z = writeFile(r, file("z.tar"), 999);
    const auto single = writeFile(r, file("b.avi"), 100);
    writeFile(r, file("z.mcap"), 5);
    fs::create_directories(file("in/sub"));
    const Files inFiles = {{"cam_1.dai", writeFile(r, file("in/cam_1.dai"), 1000)}, {"cam_2.dai", writeFile(r, file("in/cam_2.dai"), 7)}, {"empty.dai", {}}};
    writeFile(r, file("in/empty.dai"), 0), writeFile(r, file("in/.hidden"), 9), writeFile(r, file("in/sub/x.dai"), 9);
    struct Row {
        bool video;
        std::string source, metadata;
        std::vector<Files> uploads;
        std::vector<std::string> resolved;
    };
    const std::vector<Row> rows = {{true, "a.avi", "", {{{"a.avi", a}, {"a.mcap", am}}}, {"a.avi", "a.mcap"}},
                                   {true, "b.avi", "a.mcap", {{{"b.avi", single}, {"a.mcap", am}}}, {"b.avi", "a.mcap"}},
                                   {true, "in", "a.mcap", {inFiles, {{"", am}}}, {"", "+"}},
                                   {true, "z.tar", "", {{{"", z}}}, {"", ""}},
                                   {false, "a.mcap", "", {{{"", am}}}, {"", ""}}};
    const auto row = rows[static_cast<size_t>(GENERATE(range(0, 5)))];
    CAPTURE(row.video, row.source, row.metadata);
    FakeCamera camera;
    CameraCache cache(camera);
    int writes = 0;
    for(int start : {1, 2}) {
        CAPTURE(start);
        dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
        std::shared_ptr<ReplayVideo> video;
        std::shared_ptr<ReplayMetadataOnly> messages;
        if(row.video) {
            video = p.create<ReplayVideo>();
            video->setSource(file(row.source));
            if(!row.metadata.empty()) video->setMetadataFile(file(row.metadata));
        } else {
            messages = p.create<ReplayMetadataOnly>();
            messages->setSource(file(row.source));
        }
        p.start();
        REQUIRE(cache.complete.size() == row.uploads.size());
        std::vector<std::string> hashes;
        for(const auto& u : row.uploads) {
            const auto found = std::find_if(cache.complete.begin(), cache.complete.end(), [&](const auto& c) { return c.second == u; });
            REQUIRE(found != cache.complete.end());
            CHECK(cache.holds[found->first] == 1);
            hashes.push_back(found->first);
        }
        const auto at = [&](size_t upload, const std::string& name) { return CameraCache::pathOf(hashes.at(upload)) + (name.empty() ? "" : "/" + name); };
        const std::string resolved = at(0, row.resolved[0]);
        if(video) {
            CHECK(video->properties.resolvedPath == resolved);
            CHECK(video->properties.sourceHash == hashes[0]);
            CHECK_FALSE(video->properties.resolvedOnHost);
            const std::string metadata = row.resolved[1] == "+" ? at(1, "") : row.resolved[1].empty() ? "" : at(0, row.resolved[1]);
            CHECK(video->properties.resolvedMetadataPath == metadata);
            CHECK(camera.schema().nodes.at(video->id).properties == dai::utility::serialize(video->properties));
        } else {
            CHECK(messages->properties.resolvedPath == resolved);
            CHECK(messages->properties.sourceHash == hashes[0]);
            CHECK(camera.schema().nodes.at(messages->id).properties == dai::utility::serialize(messages->properties));
        }
        if(start == 1) writes = cache.writes;
        CHECK(cache.writes == writes);
        p.stop();
        CHECK(cache.held() == 0);
    }
}

TEST_CASE("an upload that fails at any step leaves nothing open and nothing in use") {
    TempDir dir;
    Rand r(1);
    fs::create_directories(dir / "in");
    for(const auto* name : {"in/cam_1.dai", "in/cam_2.dai", "a.mcap"}) writeFile(r, dir / name, 50);
    const int step = GENERATE(range(0, 8));
    FakeCamera camera;
    CameraCache cache(camera);
    cache.failAt = step;
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.create<ReplayVideo>()->setSource(dir / "in").setMetadataFile(dir / "a.mcap");
    CAPTURE(step);
    if(step < 7)
        CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("the step fails"));
    else
        CHECK_NOTHROW(p.start());
    CHECK(cache.open.empty());
    CHECK(cache.complete.size() == static_cast<size_t>(step < 4 ? 0 : step < 7 ? 1 : 2));
    CHECK(cache.held() == (step < 7 ? 0 : 2));
    cache.failRelease = true;
    CHECK_NOTHROW(p.stop());
}
TEST_CASE("an upload stops when its source changes, but a recorder may still append to a video") {
    TempDir dir;
    Rand r(1);
    fs::create_directories(dir / "in");
    for(const auto* name : {"in/cam_1.dai", "a.avi", "a.mcap", "b.avi"}) writeFile(r, dir / name, 50);
    const auto row = GENERATE(std::make_pair("in", true), std::make_pair("in", false), std::make_pair("a.avi", true), std::make_pair("b.avi", false));
    const std::string source = row.first;
    const bool longer = row.second;
    FakeCamera camera;
    CameraCache cache(camera);
    cache.onBegin = [&] { fs::resize_file(dir / (source == "in" ? "in/cam_1.dai" : source), longer ? 51 : 49); };
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.create<ReplayVideo>()->setSource(dir / source);
    CAPTURE(source, longer);
    if(source == "a.avi" && longer) {
        CHECK_NOTHROW(p.start());
        REQUIRE(cache.complete.size() == 1);
        CHECK(cache.complete.begin()->second.at("a.avi").size() == 50);
        return;
    }
    CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("source changed: " + (dir / source).string()));
    CHECK((cache.open.empty() && cache.complete.empty() && cache.held() == 0));
}
TEST_CASE("a folder of frame files that is still open is not uploaded") {
    TempDir dir;
    Rand r(1);
    fs::create_directories(dir / "rec/cam");
    writeFile(r, dir / "rec/cam/cam_1.dai", 50);
    for(int i = 0; i < 9; ++i) {
        const auto n = std::to_string(i);
        for(const auto& name : {"a" + n + "_1.txt", ".b" + n + "_1.dai", "c" + n + ".dai", "_" + n + ".dai"}) writeFile(r, dir / "rec/cam" / name, 1);
        fs::create_directories(dir / "rec/cam" / ("d" + n + "_1.dai"));
    }
    const auto row = GENERATE(std::make_pair(true, true), std::make_pair(true, false), std::make_pair(false, true));
    const bool open = row.first, inside = row.second;
    std::ofstream(dir / (inside ? "rec/cam/.dai_closed_cam" : "rec/.dai_closed_cam"), std::ios::binary) << (open ? "open" : "closed");
    FakeCamera camera;
    CameraCache cache(camera);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.create<ReplayVideo>()->setSource(dir / "rec/cam");
    if(open)
        CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring("recording is still open"));
    else
        CHECK_NOTHROW(p.start());
    REQUIRE(cache.complete.size() == static_cast<size_t>(!open));
    Files visible;
    for(const auto& e : fs::directory_iterator(dir / "rec/cam"))
        if(e.is_regular_file() && e.path().filename().string()[0] != '.') visible[e.path().filename().string()] = fileBytes(e.path());
    if(!open) CHECK(cache.complete.begin()->second == visible);
}
TEST_CASE("the start refuses replays that do not fit together into the cache of the camera, before the first upload") {
    TempDir dir;
    Rand r(seeds(3));
    FakeCamera camera;
    CameraCache cache(camera);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    std::map<std::string, uint64_t> sources;
    for(int i = r.integer(1, 4); i > 0; --i) {
        const int kind = r.integer(0, 5);
        const auto name =
            std::to_string(r.integer(0, 1)) + std::vector<std::string>{".mcap", "v.avi", "w.avi", "x.avi", "d", ".tar"}[static_cast<size_t>(kind)];
        const uint64_t size = 20 + 7 * static_cast<uint64_t>(kind), metadata = kind == 2 ? 5 : kind == 3 ? 9 : 0;
        if(kind == 4) fs::create_directories(dir / name / "sub"), writeFile(r, dir / name / ".x", 3), writeFile(r, dir / name / "sub/x", 3);
        writeFile(r, dir / (kind == 4 ? name + "/cam_1.dai" : name), size);
        if(kind == 2) writeFile(r, (dir / name).replace_extension(".mcap"), metadata);
        if(kind == 3) writeFile(r, dir / "other.mcap", metadata);
        if(kind == 5) writeFile(r, dir / name.substr(0, 1).append(".x"), 3);
        if(kind == 0) p.create<ReplayMetadataOnly>()->setSource(dir / name);
        if(kind > 0) p.create<ReplayVideo>()->setSource(dir / name);
        if(kind == 3) std::dynamic_pointer_cast<ReplayVideo>(p.getAllNodes().back())->setMetadataFile(dir / "other.mcap");
        sources[name + (kind == 3 ? "+" : "")] = size + metadata;
    }
    fs::create_directories(dir / "host");
    randomFrame(r, Type::GRAY8, 16, 10, 1, 1s)->save(dir / "host/cam_1.dai");
    writeMcap(dir / "host.mcap", Frames{randomFrame(r, Type::GRAY8, 16, 10, 1, 1s)});
    p.create<ReplayVideo>()->setRunOnHost(true).setSource(dir / "host");
    p.create<ReplayMetadataOnly>()->setRunOnHost(true).setSource(dir / "host.mcap");
    uint64_t needed = 0;
    for(const auto& s : sources) needed += s.second;
    cache.limit = needed - static_cast<uint64_t>(r.integer(0, 1));
    CAPTURE(sources, cache.limit);
    if(sources.size() > 1 && cache.limit < needed) {
        const auto text = "Replay cache needs " + std::to_string(needed) + " bytes for the " + std::to_string(sources.size());
        CHECK_THROWS_WITH(p.start(), Catch::Matchers::ContainsSubstring(text));
        CHECK(cache.calls == 0);
    } else {
        CHECK_NOTHROW(p.start());
    }
}
TEST_CASE("a replay runs on an RVC4 camera or on the host, and only the camera can open a file of the camera") {
    checkPlace<ReplayVideo>(X_LINK_RVC4, "/data/x.avi", 0);
    checkPlace<ReplayMetadataOnly>(X_LINK_RVC4, "/data/x.mcap", 2);
    checkPlace<ReplayVideo>(X_LINK_RVC4, "data/x.avi", 2);
    checkPlace<ReplayVideo>(X_LINK_MYRIAD_X, "/data/x.avi", 0);
    checkPlace<ReplayMetadataOnly>(X_LINK_MYRIAD_X, "/data/x.mcap", 2);
}

TEST_CASE("a holistic replay connects each source node to its stream of the recording, with the size and the rate of the stream") {
    const unsigned seed = seeds(4);
    Rand r(seed);
    TempDir dir, scratch;
    const bool rvc4 = seed / 2 % 2 != 0, legacy = !rvc4, archive = seed % 2 != 0;
    const std::string outer = r.integer(0, 1) ? "outer/" : "";
    const auto root = dir / "in", inner = root / outer;
    fs::create_directories(inner / ".old");
    std::ofstream(inner / ".old" / (bName + ".avi"), std::ios::binary) << "x";
    std::ofstream(inner / ".CameraCAM_A.mp4", std::ios::binary) << "x";
    Json config = {{"outputDir", "x"}};
    std::optional<float> rate[2];
    for(size_t i : {0, 1}) {
        if(r.integer(0, 1))
            rate[i] = static_cast<float>(r.integer(1, 90)), config["streams"][i ? bName : aName] = {{"fps", *rate[i]}};
        else if(r.integer(0, 1))
            config["streams"][i ? bName : aName] = Json::object();
    }
    const std::map<std::string, std::pair<bool, bool>> ends = {{"loop", {true, true}}, {"stop", {false, true}}, {"nothing", {false, false}}};
    const std::vector<std::string> names = {"loop", "stop", "nothing"};
    std::string end = "loop";
    if(r.integer(0, 1)) config["replayOnEnd"] = end = names[static_cast<size_t>(r.integer(0, 2))];
    std::optional<dai::HolisticReplayOnEnd> asked;
    if(r.integer(0, 1)) asked = dai::holisticReplayOnEndFromString(end = names[static_cast<size_t>(r.integer(0, 2))]);
    std::ofstream(inner / "record_config.json", std::ios::binary) << config;
    const auto a = makeMedia(r, scratch, inner, aName, rate[0]), b = makeMedia(r, scratch, inner, bName, rate[1]);
    writeMcap(inner / "IMU.mcap", std::vector<std::shared_ptr<dai::Buffer>>{std::make_shared<dai::IMUData>()});

    FakeCamera camera(rvc4 ? X_LINK_RVC4 : X_LINK_MYRIAD_X);
    CameraCache cache(camera);
    camera.on("getConnectedCameraFeatures", std::vector<dai::CameraFeatures>{sensor(Socket::CAM_A, "X", smallSensor), sensor(Socket::CAM_B, "X", smallSensor)});
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    auto imu = p.create<IMU>();
    std::shared_ptr<dai::Node> nodes[2];
    for(size_t i : {0, 1}) {
        const auto socket = i ? Socket::CAM_B : Socket::CAM_A;
        const int kind = legacy ? r.integer(0, 2) : 0;
        if(kind == 0) nodes[i] = p.create<Camera>()->build(socket);
        if(kind == 1) p.create<ColorCamera>()->setBoardSocket(socket), nodes[i] = p.getAllNodes().back();
        if(kind == 2) p.create<MonoCamera>()->setBoardSocket(socket), nodes[i] = p.getAllNodes().back();
    }
    const auto source = archive ? pack(root, dir / "in.tar.gz") : root;
    p.enableHolisticReplay(source.string(), asked);
    p.build();
    REQUIRE(p.isHolisticReplayEnabled());
    CAPTURE(rvc4, archive, outer, a.kind, b.kind, end);

    const auto check = [&](const auto& node, const std::string& name, const std::vector<std::string>& files) {
        CHECK(node->getLoop() == ends.at(end).first);
        if(!node->getLoop()) CHECK(node->getStopPipelineAtEnd() == ends.at(end).second);
        CHECK_FALSE(node->getPersistentUpload());
        const fs::path played = node->properties.sourcePath;
        if(rvc4) {
            CHECK(node->getArchiveEntry() == outer + name);
            CHECK((played == source || !archive));
            std::map<std::string, Bytes> packed;
            for(const auto& n : dai::utility::filenamesInArchive(played)) packed[n] = dai::utility::readFileInArchive(played, n);
            if(!archive) CHECK((packed == visibleFiles(root)));
            return;
        }
        const bool folder = files[0].find('/') != std::string::npos;
        const auto base = played.parent_path();
        CHECK(played.filename() == fs::path(folder ? name : files[0]).filename());
        for(const auto& f : files) CHECK(fileBytes(base / f) == fileBytes(inner / f));
        CHECK((archive || fs::equivalent(base, inner)));
    };
    for(size_t i : {0, 1}) {
        const auto& media = i ? b : a;
        const auto name = i ? bName : aName;
        CAPTURE(name);
        Json properties;
        if(auto n = std::dynamic_pointer_cast<Camera>(nodes[i])) properties = n->properties;
        if(auto n = std::dynamic_pointer_cast<ColorCamera>(nodes[i])) properties = n->properties;
        if(auto n = std::dynamic_pointer_cast<MonoCamera>(nodes[i])) properties = n->properties;
        CHECK(properties["mockIspWidth"] == media.size.first);
        CHECK(properties["mockIspHeight"] == media.size.second);
        if(std::dynamic_pointer_cast<Camera>(nodes[i])) CHECK(properties["mockIspFps"] == static_cast<float>(media.fps));
        const std::string replayName = media.kind == 4 ? "ReplayMetadataOnly" : "ReplayVideo";
        CHECK(wayTo(p, nodes[i]->id) == (rvc4 ? " <- " + replayName + ".out" : std::string(" <- XLinkIn.out")));
        const bool folder = media.files[0].find('/') != std::string::npos;
        const auto file = fs::path(folder ? name : media.files[0]).filename();
        const auto feeds = [&](const auto& n) { return rvc4 ? n->getArchiveEntry() == outer + name : fs::path(n->properties.sourcePath).filename() == file; };
        int found = 0;
        for(const auto& node : p.getAllNodes()) {
            if(auto n = std::dynamic_pointer_cast<ReplayMetadataOnly>(node); n && feeds(n)) {
                CHECK(media.kind == 4);
                check(n, name, media.files);
                ++found;
            }
            if(auto n = std::dynamic_pointer_cast<ReplayVideo>(node); n && feeds(n)) {
                CHECK(media.kind != 4);
                check(n, name, media.files);
                CHECK((n->getOutFrameTypeSet() && n->getOutFrameType() == (legacy ? Type::YUV420p : Type::NV12)));
                CHECK(n->getReplayMetadataFile().filename() == (media.kind == 1 && !rvc4 ? name + ".mcap" : ""));
                ++found;
            }
        }
        CHECK(found == 1);
    }
    CHECK(wayTo(p, imu->id) == (rvc4 ? " <- ReplayMetadataOnly.out" : " <- XLinkIn.out"));
}

TEST_CASE("the camera takes the calibration and the sensors of the recording when the recording has exactly one description") {
    const unsigned seed = seeds(4);
    Rand r(seed);
    TempDir dir;
    FakeCamera camera;
    camera.on("setCalibration", Json::array({true, ""}));
    camera.on("overrideCameraFeatures", Json());
    dai::EepromData eeprom;
    eeprom.productName = "recorded";
    const auto calibration = dai::CalibrationHandler(eeprom).eepromToJson();
    const std::string imu = seed == 2 ? "" : std::vector<std::string>{"", "NONE", "BMI270"}[static_cast<size_t>(r.integer(0, 2))];
    const auto features = Json(std::vector<dai::CameraFeatures>{sensor(Socket::CAM_A, "X", smallSensor)});
    int infos = 0, plain = 0;
    bool rootInfo = false, rootPlain = false;
    for(const std::string folder : {"", "a/", "b/", ".c/", "a/.d/"}) {
        fs::create_directories(dir / "in" / folder);
        const bool hidden = folder.find('.') != std::string::npos;
        const bool info = seed == 0 ? false : seed == 1 ? folder == "a/" || folder == "b/" : seed == 2 ? folder.empty() : r.integer(0, 3) == 0;
        const bool plainFile = seed == 0 ? folder.empty() : seed < 3 ? false : r.integer(0, 2) == 0;
        if(info) {
            std::ofstream(dir / "in" / folder / "camera_info.json", std::ios::binary)
                << (hidden ? Json() : Json{{"calibration", calibration}, {"camera_features", features}, {"imu", imu}});
            infos += !hidden, rootInfo |= folder.empty();
        }
        if(plainFile)
            std::ofstream(dir / "in" / folder / "calibration.json", std::ios::binary) << (hidden ? Json() : calibration), plain += !hidden,
                rootPlain |= folder.empty();
    }
    const bool hasImu = seed != 2 && r.integer(0, 1) != 0;
    if(hasImu) std::ofstream(dir / "in/a/IMU.mcap", std::ios::binary) << "x";
    std::ofstream(dir / "in/x.txt", std::ios::binary) << "x";
    const bool useInfo = infos == 1 || rootInfo, usePlain = infos == 0 && (plain == 1 || rootPlain);
    CAPTURE(infos, plain, rootInfo, rootPlain, imu, hasImu);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    p.enableHolisticReplay((r.integer(0, 1) ? dir / "in" : pack(dir / "in", dir / "in.tar.gz")).string());
    REQUIRE(camera.calls("setCalibration").size() == static_cast<size_t>(useInfo || usePlain));
    if(useInfo || usePlain) CHECK(camera.lastArgs("setCalibration").dump().find("recorded") != std::string::npos);
    REQUIRE(camera.calls("overrideCameraFeatures").size() == static_cast<size_t>(useInfo));
    if(useInfo) CHECK(camera.lastArgs("overrideCameraFeatures") == Json::array({features, imu.empty() && !hasImu ? "NONE" : imu}));
}
