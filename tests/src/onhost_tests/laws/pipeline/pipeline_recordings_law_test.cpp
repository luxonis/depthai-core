#include <fstream>

#include "depthai/utility/Compression.hpp"
#include "pipeline_rig.hpp"
namespace fs = std::filesystem;
using dai::node::RecordVideo;
using Files = std::map<std::string, std::string>;  // Relative path and content

static const fs::path base = fs::temp_directory_path();  // One test changes TMPDIR
struct TempFolder {
    const fs::path path = base / ("recordings-law-" + std::to_string(std::random_device{}()));
    explicit TempFolder(bool forProduct = false) {  // The product uses it for its temporary files
        fs::create_directories(path);
        if(forProduct) setenv("TMPDIR", path.c_str(), 1);
    }
    ~TempFolder() {
        fs::remove_all(path);
        setenv("TMPDIR", base.c_str(), 1);
    }
    Files files() const {
        Files found;
        std::error_code gone;  // The product can remove a folder at the same time
        for(fs::recursive_directory_iterator entry(path, gone), end; entry != end; entry.increment(gone)) {
            if(!entry->is_regular_file(gone)) continue;
            std::ifstream in(entry->path(), std::ios::binary);
            found[entry->path().lexically_relative(path).generic_string()] = {std::istreambuf_iterator<char>(in), {}};
        }
        return found;
    }
};
enum Fault { NONE, READ, REMOVE, ALREADY_REMOVED, PREPARE };
struct Store {  // The recordings on one camera
    std::mutex mtx;
    std::map<std::string, Files> recordings;
    std::map<std::string, Fault> faults;
    std::vector<int64_t> nodes;                    // Their last status comes with the preparation of the download
    bool prepareFails = false, faultsEnd = false;  // faultsEnd: a fault comes one time
    std::multiset<std::string> downloaded, removed;
    Fault fault(const std::string& name) {
        return faultsEnd ? std::exchange(faults[name], NONE) : faults[name];
    }
    std::multiset<std::string> names() {
        std::lock_guard<std::mutex> lock(mtx);
        std::multiset<std::string> all;
        for(const auto& [name, _] : recordings) all.insert(name);
        return all;
    }
    void attach(FakeCamera& camera) {
        camera.on("recordStoreList", Json::array());
        camera.on("recordStorePrepareDownload", Json::array());
        camera.on("recordStorePrepareDownload", [this](const Json&) {
            if(prepareFails) throw std::runtime_error("busy");
            auto all = Json::array();
            for(const auto id : nodes) {
                dai::RecordStatus status;
                status.setSequenceNum(3);
                status.frameCount = static_cast<int32_t>(100 + id);
                all.push_back({id, dai::utility::serialize(status)});
            }
            return all;
        });
        camera.on("recordStoreListFiles", Json::array());
        camera.on("recordStoreListFiles", [this](const Json& args) {
            std::lock_guard<std::mutex> lock(mtx);
            const std::string name = args[0];
            if(faults[name] == READ && fault(name) == READ) throw std::runtime_error("read error");
            downloaded.insert(name);
            auto all = Json::array();
            for(const auto& [file, content] : recordings.at(name)) all.push_back({file, content.size()});
            return all;
        });
        camera.on("recordStoreReadChunkStream", [this, &camera](const Json& args) {
            std::lock_guard<std::mutex> lock(mtx);
            const auto part = recordings.at(args[0]).at(args[1]).substr(args[2], args[3]);
            camera.send(args[4], FakeCamera::Bytes(part.begin(), part.end()));
            return Json(part.size());
        });
        camera.on("recordStoreDelete", [this](const Json& args) {
            std::lock_guard<std::mutex> lock(mtx);
            const std::string name = args[0];
            const auto now = fault(name);
            if(now == REMOVE) throw std::runtime_error("no permission");
            removed.insert(name);
            if(now == ALREADY_REMOVED) throw std::runtime_error("Record recording does not exist: " + name);
            recordings.erase(name);
            return Json();
        });
    }
};

TEST_CASE("each recording comes to the host one time when its pipeline ends, and stays on the camera only if the program or an error says so") {
    const auto seed = seeds(4);
    Rand r(seed);
    const bool endsBySelf = seed % 3 == 1;  // The pipeline of the camera ends before stop(), and an error goes away: the host tries again
    TempFolder host;
    std::array<Store, 2> stores;
    Rig rig(2);
    Files expected;
    using Names = std::multiset<std::string>;
    std::array<Names, 2> stay, removed, downloaded;
    for(int c = 0; c < 2; ++c) {
        auto& store = stores[c];
        store.attach(*rig.cameras[c]);
        store.faultsEnd = endsBySelf;
        store.prepareFails = seed % 3 == 0 && c == 1;
        for(int g = r.integer(3, 5); g > 0; --g) {
            const std::string name = "rec" + std::to_string(c) + std::to_string(g), folder = "camera" + std::to_string(c);
            const bool legacy = r.integer(0, 1), videoIsThere = endsBySelf || r.integer(0, 3) > 0;
            const bool failsOnce = endsBySelf && g == 1;  // The second try must remove it
            bool transfer = failsOnce, keep = false;
            const auto fault = store.faults[name] = failsOnce ? REMOVE : Fault(r.integer(0, 3));
            Files onHost;
            auto& files = store.recordings[name];
            for(int n = r.integer(1, 3); n > 0; --n) {
                const auto node = RecordVideo::create(rig.devices[c]);
                const std::string stream = name + "-" + std::to_string(n);
                const bool nodeTransfer = failsOnce || r.integer(0, 1), nodeKeep = !failsOnce && r.integer(0, 2) == 0;
                node->setRecordingName(name).setTransferToHost(nodeTransfer).setKeepOnDevice(nodeKeep).setOutputDirectory(host.path / folder);
                transfer |= nodeTransfer, keep |= nodeKeep;
                const auto video = "legacy/" + std::to_string(n) + "/" + stream, metadata = "meta/" + stream + ".mcap";
                if(legacy) node->setRecordVideoFile(host.path / (video + ".mp4"));
                CHECK_FALSE(node->runOnHost());  // Also before the node is in a pipeline
                rig.p.add(node);
                store.nodes.push_back(node->id);
                if(!legacy) {
                    node->setStreamName(stream);
                    files[stream + "/0.mp4"] = std::string(static_cast<size_t>(r.integer(0, 4) == 0 ? 1200000 : r.integer(0, 5000)),
                                                           static_cast<char>('a' + n));  // More than one part of 1 MB
                    files[stream + "/more/index.json"] = stream;
                    for(const auto& [file, content] : files) onHost[folder + "/" + name + "/" + file] = content;
                    continue;
                }
                if(videoIsThere) files[stream + ".mp4"] = onHost[video + ".mp4"] = "video of " + stream;
                if(videoIsThere) files["parts/" + stream + "_s12.mp4"] = onHost[video + "_s12.mp4"] = "part 12 of " + stream;
                files[stream + ".mcap"] = "metadata of " + stream;
                if(r.integer(0, 1)) node->setRecordMetadataFile(host.path / metadata), onHost[metadata] = files[stream + ".mcap"];
                for(const auto& other : std::vector<std::string>{".hidden.mp4", stream + "_sx.mp4", stream + "_s.mp4", stream + ".txt", "x" + stream + ".mp4"})
                    files[other] = "not for the host";
            }
            const bool read = transfer && !store.prepareFails && (fault != READ || endsBySelf);
            const bool remove = read && !keep && (!legacy || videoIsThere) && (fault != REMOVE || endsBySelf);
            if(read) expected.insert(onHost.begin(), onHost.end()), downloaded[c].insert(name);
            if(remove) removed[c].insert(name);
            if(!remove || fault == ALREADY_REMOVED) stay[c].insert(name);
        }
    }
    rig.p.start();
    if(endsBySelf) {
        for(const auto& camera : rig.cameras) camera->pipelineRunning = false;
        CHECK(soon([&] { return stores[0].names() == stay[0] && stores[1].names() == stay[1] && host.files() == expected; }));
        CHECK(rig.p.isRunning());
    }
    rig.p.stop();
    rig.p.wait();
    CHECK(host.files() == expected);
    for(int c = 0; c < 2; ++c) {
        CHECK(stores[c].names() == stay[c]);
        CHECK(stores[c].removed == removed[c]);
        CHECK(stores[c].downloaded == downloaded[c]);
        for(const auto id : stores[c].nodes) {
            const auto status = std::static_pointer_cast<RecordVideo>(rig.p.getNode(id))->getStatus();
            CHECK((status ? int64_t(status->frameCount) : -1) == (stores[c].prepareFails ? -1 : 100 + id));
        }
    }
}

static void setCameras(FakeCamera& camera) {
    camera.on("getConnectedCameraFeatures", std::vector<dai::CameraFeatures>{FakeCamera::sensor(Socket::CAM_A, dai::CameraSensorType::COLOR, {{640, 400}})});
    camera.on("getConnectedIMU", "BMI270");
    camera.on("overrideCameraFeatures", Json());
    camera.on("setCalibration", Json::array({true, ""}));
    dai::EepromData board;
    board.boardName = "board";
    camera.setCalibration(dai::CalibrationHandler(board));
}
static void addSensors(dai::Pipeline& p) {
    p.create<dai::node::IMU>()->enableIMUSensor(dai::IMUSensor::ACCELEROMETER_RAW, 100);
    p.create<dai::node::Camera>()->build(Socket::CAM_A)->requestOutput({640, 400})->createOutputQueue();
}
template <typename Node>
static std::vector<std::shared_ptr<Node>> nodesOf(const dai::Pipeline& p) {
    std::vector<std::shared_ptr<Node>> found;
    for(const auto& node : p.getAllNodes())
        if(const auto n = std::dynamic_pointer_cast<Node>(node)) found.push_back(n);
    return found;
}

TEST_CASE("a holistic recording ends in one archive with all its files and leaves nothing else, and its replay changes no file") {
    const auto [rvc4, byEnvironment, waits, fault] = GENERATE(table<bool, bool, bool, Fault>(
        {{true, false, true, NONE}, {true, false, true, READ}, {true, false, false, PREPARE}, {false, false, true, NONE}, {false, true, false, NONE}}));
    CAPTURE(rvc4, byEnvironment, waits, fault);
    const TempFolder out, temp(true);
    dai::RecordConfig config;
    config.outputDir = out.path;
    config.syncCameraOutputs = false;
    config.videoEncoding.enabled = rvc4;
    std::ofstream(temp.path / "config.json") << Json(config);
    const Files onCamera{{"CameraCAM_A/0.mp4", "video"}, {"CameraCAM_A/index.json", "{}"}, {"CameraCAM_A/.lock", "not a part of the recording"}};
    FakeCamera camera(rvc4 ? X_LINK_RVC4 : X_LINK_MYRIAD_X);
    setCameras(camera);
    Store store;
    store.attach(camera);
    store.prepareFails = fault == PREPARE;
    {
        dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
        addSensors(p);
        CHECK_FALSE(p.isHolisticRecordEnabled());
        if(byEnvironment) setenv("DEPTHAI_RECORD", (temp.path / "config.json").c_str(), 1);
        if(!byEnvironment) p.enableHolisticRecord(config);
        p.start();
        unsetenv("DEPTHAI_RECORD");
        CHECK(p.isHolisticRecordEnabled());
        const auto records = nodesOf<RecordVideo>(p);
        REQUIRE(records.size() == 1);
        if(rvc4) {
            store.recordings[records[0]->getRecordingName()] = onCamera;
            store.faults[records[0]->getRecordingName()] = fault;
        }
        std::atomic<int> received{0};
        std::vector<dai::Node::Input*> inputs{&nodesOf<dai::node::RecordMetadataOnly>(p).at(0)->input};
        if(!rvc4) inputs.push_back(&records[0]->input);  // On RVC2 the host records the video too
        for(auto* input : inputs) input->addCallback([&received] { ++received; });
        const auto schema = camera.schema();
        for(const auto& c : schema.connections) {
            const auto stream = streamOf(schema.nodes.at(c.node2Id));
            for(int i = 1; i < 4 && !stream.empty(); ++i) {
                std::shared_ptr<dai::Buffer> message = frameOf(cv::Mat::zeros(400, 640, CV_8UC3), dai::ImgFrame::Type::NV12);
                if(schema.nodes.at(c.node1Id).name == "IMU") message = std::make_shared<dai::IMUData>();
                message->setSequenceNum(i);
                camera.send(stream, message);
            }
        }
        CHECK(soon([&] { return received == 3 * int(inputs.size()) && inputs.back()->getSize() + inputs[0]->getSize() == 0; }));
        if(waits) p.stop(), p.wait();
        if(waits && fault == NONE) CHECK(out.files().size() == 1);  // The archive is there before the end of the pipeline object
    }
    CHECK(store.names().size() == (fault == NONE ? 0 : 1));
    if(fault != NONE) {
        for(const auto& [file, _] : out.files()) CHECK(file.rfind("recording_", 0) != 0);  // No archive
        return;
    }
    REQUIRE(out.files().size() == 1);
    const auto recording = out.path / out.files().begin()->first;
    std::multiset<std::string> expected{"record_config.json", "camera_info.json", "IMU.mcap"};
    if(rvc4) expected.insert({"CameraCAM_A/0.mp4", "CameraCAM_A/index.json"});
    if(!rvc4) expected.insert({"CameraCAM_A.avi", "CameraCAM_A.mcap"});
    const auto names = dai::utility::filenamesInArchive(recording);
    CHECK(std::multiset<std::string>(names.begin(), names.end()) == expected);
    if(rvc4) {
        const auto video = dai::utility::readFileInArchive(recording, "CameraCAM_A/0.mp4");
        CHECK(std::string(video.begin(), video.end()) == "video");
        return;
    }
    if(byEnvironment) return;
    TempFolder folder;
    std::vector<fs::path> paths;
    for(const auto& name : names) paths.push_back(folder.path / name);
    dai::utility::extractFiles(recording, names, paths);
    for(const std::string end : {"stop from the API", "stop", "wrong text"}) {  // The others come from the environment
        const auto source = end == "stop" ? folder.path : recording;
        const auto archive = out.files(), files = folder.files(), others = temp.files();
        {
            dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
            addSensors(p);
            const auto before = camera.calls("overrideCameraFeatures").size();
            if(end == "stop from the API") {
                p.enableHolisticReplay(source.string(), dai::HolisticReplayOnEnd::STOP);
                CHECK(camera.calls("overrideCameraFeatures").size() > before);  // The program can ask for the sensors of the recording before the start
            }
            if(end != "stop from the API") setenv("DEPTHAI_REPLAY", source.c_str(), 1), setenv("DEPTHAI_REPLAY_ON_END", end.c_str(), 1);
            p.start();
            unsetenv("DEPTHAI_REPLAY"), unsetenv("DEPTHAI_REPLAY_ON_END");
            const auto videos = nodesOf<dai::node::ReplayVideo>(p);
            const auto messages = nodesOf<dai::node::ReplayMetadataOnly>(p);
            const bool replays = end != "wrong text";
            CHECK(p.isHolisticReplayEnabled() == replays);
            REQUIRE((videos.size() == replays && messages.size() == replays));
            if(replays) CHECK((!videos[0]->getLoop() && !messages[0]->getLoop()));
            CHECK((camera.calls("overrideCameraFeatures").size() > before) == replays);  // The sensors of the recording
        }
        CHECK((out.files() == archive && folder.files() == files));
        CHECK(temp.files() == others);
    }
}

TEST_CASE(
    "a pipeline refuses to record and to replay at the same time, in a missing folder and while it runs, and records, replays or debugs only one camera") {
    TempFolder folder;
    const auto archive = (folder.path / "a.tar").string();
    fs::create_directories(archive);
    std::ofstream(folder.path / "file") << "x";
    dai::RecordConfig config, missing;
    config.outputDir = folder.path;
    missing.outputDir = folder.path / "file" / "missing";
    Rig rig(2);
    for(auto& camera : rig.cameras) setCameras(*camera);
    dai::Pipeline record(rig.devices[0]), replay(rig.devices[0]);
    CHECK_THROWS(record.enableHolisticRecord(missing));
    CHECK_FALSE(record.isHolisticRecordEnabled());
    CHECK_THROWS(record.enableHolisticReplay((folder.path / "missing").string()));
    CHECK_FALSE(record.isHolisticReplayEnabled());
    record.enableHolisticRecord(config);
    CHECK_THROWS_WITH(record.enableHolisticReplay(archive), ContainsSubstring("while record is enabled"));
    CHECK((record.isHolisticRecordEnabled() && !record.isHolisticReplayEnabled()));
    replay.enableHolisticReplay(archive);
    CHECK_THROWS_WITH(replay.enableHolisticRecord(config), ContainsSubstring("while replay is enabled"));
    CHECK((replay.isHolisticReplayEnabled() && !replay.isHolisticRecordEnabled()));

    rig.script(0), rig.script(1);
    const std::string by = GENERATE("the program", "DEPTHAI_RECORD", "DEPTHAI_REPLAY", "pipeline debugging");
    if(by == "the program") rig.p.enableHolisticRecord(config);
    if(by[0] == 'D') setenv(by.c_str(), folder.path.c_str(), 1);
    rig.p.enablePipelineDebugging(by == "pipeline debugging");
    CHECK_THROWS_WITH(rig.p.start(), ContainsSubstring("not supported") && ContainsSubstring("device"));
    if(by[0] == 'D') unsetenv(by.c_str());
    dai::Pipeline running(false);
    running.create<HostNode>();
    running.start();
    CHECK_THROWS_WITH(running.enableHolisticRecord(config), ContainsSubstring("while pipeline is running"));
    CHECK_THROWS_WITH(running.enableHolisticReplay(archive), ContainsSubstring("while pipeline is running"));
}
