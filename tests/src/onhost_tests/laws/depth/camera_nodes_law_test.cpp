#include <depthai/pipeline/node/host/Replay.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

#include "board.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::node::Camera;
using dai::node::StereoDepth;
using dai::node::Thermal;
using dai::node::ToF;

static std::string refusal(const std::function<void()>& call) {
    try {
        call();
    } catch(const std::exception& e) {
        return e.what();
    }
    return "";
}
static std::string buildRefusal(dai::Pipeline& p) {
    p.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);
    return refusal([&] {  // The first two steps of start()
        p.build();
        for(const auto& node : p.getAllNodes()) node->postBuildStage();
    });
}
static bool sees(const dai::CameraFeatures& f, Sensor type) {
    return std::find(f.supportedTypes.begin(), f.supportedTypes.end(), type) != f.supportedTypes.end();
}

TEST_CASE("ToF takes a free socket with its sensor, Thermal one that no other Thermal uses, and Camera each socket that is not thermal, or they refuse it") {
    int thermals = 0, tofs = 0, refused = 0;
    const std::vector<Socket> sockets = {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C, Socket::CAM_D, Socket::CAM_E};
    Board boards[] = {Board(Platform::RVC4), Board(Platform::RVC2)};
    const unsigned first = seeds(1) * 100;
    for(unsigned seed = first; seed < first + 100; ++seed) {
        Rand r(seed);
        auto& board = boards[r.integer(0, 1)];
        std::vector<dai::CameraFeatures> features;
        for(auto socket : sockets)
            if(r.integer(0, 3)) {
                const auto type = std::array{Sensor::COLOR, Sensor::MONO, Sensor::TOF, Sensor::TOF, Sensor::THERMAL, Sensor::THERMAL}[r.integer(0, 5)];
                features.push_back(FakeCamera::sensor(socket, type, {type == Sensor::TOF ? std::pair{1344, 7244} : std::pair{1280, 800}}));
                auto& types = features.back().supportedTypes;
                if(r.integer(0, 1)) types.insert(types.begin() + r.integer(0, 1), Sensor::MONO);
            }
        std::shuffle(features.begin(), features.end(), r.g);
        board.setFeatures(features);
        dai::Pipeline p(false);
        std::set<Socket> cameras, thermal, tof;
        for(int i = 0; i < 6; ++i) {
            const int kind = r.integer(0, 2);
            const auto asked = r.integer(0, 1) ? Socket::AUTO : sockets[r.integer(0, 4)];
            std::vector<Socket> order;  // Of the automatic choice
            if(kind == 0) order = {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C};
            if(kind == 1) order = {Socket::CAM_E};
            if(kind != 0)
                for(const auto& f : features) order.push_back(f.socket);
            if(asked != Socket::AUTO) order = {asked};
            std::optional<Socket> want;
            for(auto socket : order)
                for(const auto& f : features) {
                    if(want || f.socket != socket) continue;
                    const bool hot = sees(f, Sensor::THERMAL), noCamera = hot && (asked == Socket::AUTO || board.rvc4());  // On RVC2 the user can name it
                    if(kind == 0 && !noCamera) want = socket;
                    if(kind == 1 && hot && !thermal.count(socket)) want = socket;
                    if(kind == 2 && sees(f, Sensor::TOF) && !cameras.count(socket) && !tof.count(socket)) want = socket;
                }
            CAPTURE(seed, i, kind, asked, board.rvc4(), want);
            const auto check = [&](auto build, auto socketOf, std::set<Socket>& used) {
                CHECK_THROWS(socketOf());
                const auto text = refusal(build);
                CAPTURE(text);
                REQUIRE(text.empty() == want.has_value());
                if(!want) {
                    ++refused;
                    const auto type = kind == 1 ? Sensor::THERMAL : Sensor::TOF;
                    const bool exists = std::any_of(features.begin(), features.end(), [&](const auto& f) { return sees(f, type); });
                    if(kind != 0 && asked == Socket::AUTO) CHECK((text.find("already used") != std::string::npos) == exists);
                    return;
                }
                used.insert(*want);
                CHECK(socketOf() == *want);
                CHECK_THAT(refusal(build), ContainsSubstring("already built"));
            };
            if(kind == 0) {
                const auto node = p.create<Camera>(board.device);
                check([&] { node->build(asked); }, [&] { return node->getBoardSocket(); }, cameras);
            } else if(kind == 1) {
                const auto node = p.create<Thermal>(board.device);
                check([&] { node->build(asked); }, [&] { return node->getBoardSocket(); }, thermal);
                thermals += want.has_value();
            } else {
                const auto node = p.create<ToF>(board.device);
                check([&] { node->build(asked, dai::ToFConfig::Profile::LOW_RANGE); }, [&] { return node->tofBaseNode.getBoardSocket(); }, tof);
                tofs += want.has_value();
            }
        }
    }
    CHECK(std::min({thermals, tofs, refused}) > 0);
}

TEST_CASE("Camera accepts a sensor mode of its list with an FPS in the range of the mode, and nothing else") {
    Board board;
    auto sensor = FakeCamera::sensor(Socket::CAM_A, Sensor::COLOR, {{4000, 3000}, {1920, 1080}, {1280, 800}});
    auto& modes = sensor.configs;
    for(size_t i = 0; i < 3; ++i) modes[i].minFps = 2.f + i, modes[i].maxFps = 30.f * (i + 1);
    board.setFeatures({sensor});
    dai::Pipeline p(false);
    int good = 0;
    for(uint32_t width : {1280, 1920, 4000, 4001})
        for(uint32_t height : {800, 1080, 3000, 3001})
            for(std::optional<float> fps : {std::optional<float>{}, {1.5f}, {2.f}, {3.f}, {4.f}, {30.f}, {30.5f}, {60.f}, {90.f}, {90.5f}}) {
                const auto camera = p.create<Camera>(board.device);
                const auto mode = std::find_if(
                    modes.begin(), modes.end(), [&](const auto& m) { return m.width == static_cast<int>(width) && m.height == static_cast<int>(height); });
                const auto text = refusal([&] { camera->build(Socket::CAM_A, Size{width, height}, fps); });
                CAPTURE(width, height, fps, text);
                if(width > 4000 || height > 3000) {
                    CHECK_THAT(text, ContainsSubstring("maximum supported resolution is 4000x3000"));
                } else if(mode == modes.end()) {
                    CHECK_THAT(text, ContainsSubstring("check the supported resolutions"));
                } else if(fps && (*fps < mode->minFps || *fps > mode->maxFps)) {
                    CHECK_THAT(text, ContainsSubstring("supported range is " + std::to_string(mode->minFps) + " - " + std::to_string(mode->maxFps)));
                } else {
                    REQUIRE(text.empty());
                    CHECK((camera->getMaxWidth() == width && camera->getMaxHeight() == height));
                    ++good;
                }
            }
    CHECK(good > 15);
    const auto automatic = p.create<Camera>(board.device)->build(Socket::CAM_A);
    CHECK((automatic->getMaxWidth() == 4000 && automatic->getMaxHeight() == 3000));
    const auto unbuilt = p.create<Camera>(board.device);
    CHECK_THROWS(unbuilt->getMaxWidth());
    CHECK_THROWS(unbuilt->requestOutput({640, 400}));
    CHECK_THROWS(unbuilt->requestFullResolutionOutput());
    CHECK_THAT(refusal([] { Camera::create()->build(); }), ContainsSubstring("Device pointer is not valid"));
    CHECK_THAT(refusal([] { Thermal::create()->build(); }), ContainsSubstring("Device pointer is not valid"));
    CHECK_THAT(refusal([] { ToF::create(nullptr)->build(); }), ContainsSubstring("Device pointer is not valid"));
}

TEST_CASE("each request of a Camera is a new output, the largest size and the highest FPS count, and no output may stay unused") {
    Board board;  // CAM_A: 8000 x 6000, the default mode is 4000 x 3000
    const unsigned first = seeds(1) * 100;
    for(unsigned seed = first; seed < first + 100; ++seed) {
        CAPTURE(seed);
        Rand r(seed);
        dai::Pipeline p(false);
        const auto camera = p.create<Camera>(board.device)->build(Socket::CAM_A);
        std::set<dai::Node::Output*> outputs;
        float fps = 0;
        Size largest{0, 0};
        int unused = 0;
        for(int n = r.integer(1, 5); n > 0; --n) {
            const auto rate = r.integer(0, 1) ? std::optional(static_cast<float>(r.integer(1, 60))) : std::nullopt;
            Size size{r.integer(1, 5000), r.integer(1, 5000)};
            dai::Node::Output* out = nullptr;
            const int kind = r.integer(0, 3);
            fps = std::max(fps, kind == 2 ? 7.f : rate.value_or(0));
            switch(kind) {
                case 0:
                    for(float bad : {-0.01f, 1.01f}) CHECK_THROWS(camera->requestOutput(size, {}, dai::ImgResizeMode::CROP, rate, {}, bad));
                    out = camera->requestOutput(size, {}, dai::ImgResizeMode::CROP, rate, {}, 1.f);
                    break;
                case 1:
                    out = camera->requestIspOutput(rate);
                    size = {0, 0};
                    break;
                case 2: {
                    dai::ImgFrameCapability wish;
                    wish.size.value = size;
                    wish.fps.value = std::vector{7.f, 1.f};  // The best one is the first
                    if(r.integer(0, 1)) wish.fps.value = std::pair{1.f, 7.f};
                    out = camera->requestOutput(wish, false);
                    break;
                }
                default: {
                    const bool highest = r.integer(0, 1);
                    out = camera->requestFullResolutionOutput({}, rate, highest);
                    size = highest ? Size{8000, 6000} : Size{4000, 3000};
                }
            }
            largest = {std::max(largest.first, size.first), std::max(largest.second, size.second)};
            REQUIRE(out != nullptr);
            CHECK(outputs.insert(out).second);
            const int use = r.integer(0, 3);
            if(use == 0) ++unused;
            if(use == 1) out->createOutputQueue();
            if(use > 1) out->link(p.create<dai::node::ImageManip>()->inputImage);
        }
        CHECK(camera->getMaxRequestedFps() == (fps > 0 ? fps : 30));
        CHECK(Size{camera->getMaxRequestedWidth(), camera->getMaxRequestedHeight()} == (largest.first ? largest : Size{8000, 6000}));
        const auto text = buildRefusal(p);
        CAPTURE(text, unused);
        CHECK(text.empty() == (unused == 0));
        if(unused) CHECK_THAT(text, ContainsSubstring("There is(are) " + std::to_string(unused) + " "));
    }
}

TEST_CASE("the build of a pipeline refuses an output that the platform does not have") {
    for(auto platform : {Platform::RVC2, Platform::RVC4}) {
        Board board(platform);
        board.setFeatures({FakeCamera::sensor(Socket::CAM_D, Sensor::TOF, {{1344, 7244}}), FakeCamera::sensor(Socket::CAM_E, Sensor::THERMAL, {{256, 192}})});
        for(bool queue : {false, true})
            for(int row = 0; row < 7; ++row) {
                dai::Pipeline p(false);
                const auto thermal = p.create<Thermal>(board.device)->build();
                const auto tof = p.create<ToF>(board.device)->build();
                auto* out = std::array{&thermal->raw, &thermal->color, &tof->rawDepth, &tof->phase, &tof->depth, &tof->confidence, &tof->amplitude}[row];
                queue ? void(out->createOutputQueue()) : out->link(p.create<dai::node::ImageManip>()->inputImage);
                const bool good = platform == Platform::RVC2 ? row != 0 : row != 2 && row != 3;
                const auto text = buildRefusal(p);
                CAPTURE(int(platform), queue, row, text);
                CHECK(text.empty() == good);
                if(!good) CHECK_THAT(text, ContainsSubstring(std::array{"raw output is RVC4 only", "", "rawDepth", "Phase"}[row]));
            }
    }
}

TEST_CASE("StereoDepth accepts a rectification mesh with one point of 8 bytes for each step of the input, and no other size") {
    Board boards[] = {Board(Platform::RVC2), Board(Platform::RVC4)};
    const unsigned first = seeds(1) * 100;
    for(unsigned seed = first; seed < first + 100; ++seed) {
        Rand r(seed);
        const bool rvc4 = seed & 1, up = seed & 2, calibrated = seed & 12;
        auto& board = boards[rvc4];
        board.camera.on("isCalibrationAvailable", calibrated);
        if(calibrated) {
            const float baseline = r.integer(0, 1) ? 7.5f : -7.5f;
            const std::vector<float> t = up ? std::vector<float>{-1, baseline, 0} : std::vector<float>{baseline, 1, 0};
            dai::EepromData eeprom;
            eeprom.cameraData[Socket::CAM_C];
            dai::CalibrationHandler calibration(eeprom);
            calibration.setCameraExtrinsics(Socket::CAM_B, Socket::CAM_C, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, t, t);
            board.camera.setCalibration(calibration);
        }
        dai::Pipeline p(false);
        const auto stereo = p.create<StereoDepth>(board.device);
        const int width = 16 * r.integer(20, 80), height = 2 * r.integer(100, 400), stepX = r.integer(1, 64), stepY = r.integer(1, 64);
        const auto points = [&](int w, int h) { return static_cast<size_t>(w / stepX + 1) * (h / stepY + 1); };
        const bool transposed = rvc4 && up && calibrated;  // RVC4 turns the images of a vertical pair
        const size_t bytes = 8 * points(transposed ? height : width, transposed ? width : height);
        const size_t sizes[] = {bytes, bytes + 8, 8 * points(height, width), 8 * points(width, height), bytes + 8};
        const size_t loaded = sizes[seed % 5];
        const std::vector<uint8_t> mesh(loaded);
        CHECK_THROWS(stereo->loadMeshData(mesh, std::vector<uint8_t>(loaded + 1)));
        stereo->setMeshStep(stepX, stepY);
        const int ignored = seed % 5 < 4 ? 0 : 1 + seed / 5 % 5;  // Each fifth input has a wrong mesh and a reason to ignore it
        const bool noMesh = ignored == 1, ownSize = ignored == 2, rectify = ignored != 3, homography = ignored == 4;
        if(!noMesh) stereo->loadMeshData(mesh, mesh);
        if(ownSize) stereo->setInputResolution(width, height);
        stereo->setRectification(rectify);
        if(homography) stereo->useHomographyRectification(true);
        const bool linked = ignored != 5;
        for(auto [socket, input] : {std::pair{Socket::CAM_B, &stereo->left}, {Socket::CAM_C, &stereo->right}}) {
            const auto camera = p.create<Camera>(board.device)->build(socket);
            camera->requestOutput({640, 400})->createOutputQueue();
            auto* out = camera->requestOutput({width, height});
            linked || input == &stereo->left ? out->link(*input) : void(out->createOutputQueue());
        }
        const bool used = !noMesh && !ownSize && linked && (rvc4 ? rectify : !homography);
        const auto text = buildRefusal(p);
        CAPTURE(seed, rvc4, up, calibrated, width, height, stepX, stepY, loaded, bytes, used, text);
        REQUIRE(text.empty() == (!used || loaded == bytes));
        if(!text.empty()) CHECK_THAT(text, ContainsSubstring("expected " + std::to_string(bytes) + " bytes"));
    }
}

TEST_CASE("the log level of a group is the level of each of its nodes") {
    Board board;
    board.camera.on("setNodeLogLevel", Json());
    dai::Pipeline p(false);
    const auto group = p.create<dai::node::NeuralAssistedStereo>(board.device);
    group->setLogLevel(dai::LogLevel::CRITICAL);
    std::multiset<Json> want, got;
    for(const auto& node : group->getNodeMap())
        if(!node->runOnHost()) want.insert(Json::array({node->id, dai::LogLevel::CRITICAL}));
    for(const auto& call : board.camera.calls("setNodeLogLevel")) got.insert(call.args);
    CHECK(want.size() == 4);  // Rectification, NeuralDepth, Vpp, StereoDepth
    CHECK(got == want);
}

TEST_CASE("a depth node for the hardware of RVC4 is refused with the reason on a device that cannot run it") {
    using namespace dai::node;
    Board rvc4, rvc2(Platform::RVC2);
    const auto refused = [](Board& board, auto type) {
        dai::Pipeline p(false);
        return refusal([&] { (void)p.create<typename decltype(type)::element_type>(board.device); });
    };
    const std::shared_ptr<GPUStereo> gpu;
    const std::shared_ptr<NeuralDepth> neural;
    const std::shared_ptr<NeuralAssistedStereo> nas;
    CHECK((refused(rvc4, gpu) + refused(rvc4, neural) + refused(rvc4, nas)).empty());
    rvc4.set({SMALL, false, true, false, {}});
    CHECK_THAT(refused(rvc4, gpu), ContainsSubstring("with a GPU"));
    CHECK_THAT(refused(rvc4, neural), ContainsSubstring("update LuxonisOS"));
    CHECK_THAT(refused(rvc2, gpu), ContainsSubstring("only supported on RVC4"));
    CHECK_THAT(refused(rvc2, neural), ContainsSubstring("not supported on RVC2"));
    CHECK_THAT(refused(rvc2, nas), ContainsSubstring("not supported on RVC2"));
}

TEST_CASE("a Camera with a recording has the size and the FPS of the user, else those of the recording, else 30 FPS") {
    const auto folder = std::filesystem::temp_directory_path() / ("recordings-" + std::to_string(std::random_device{}()));
    std::filesystem::create_directories(folder / "pictures");
    Rand r(1);
    cv::imwrite((folder / "pictures" / "frame_0.png").string(), randomImage(r, 64, 48, CV_8UC3));
    cv::VideoWriter video((folder / "video.avi").string(), cv::VideoWriter::fourcc('M', 'J', 'P', 'G'), 12, {96, 80});
    for(int i = 0; i < 3; ++i) video.write(randomImage(r, 96, 80, CV_8UC3));
    video.release();
    const std::vector<std::pair<const char*, std::tuple<int, int, float>>> sources = {
        {"pictures", {64, 48, 0.f}}, {"video.avi", {96, 80, 12.f}}, {"a.tar", {0, 0, 0.f}}, {"a.tar.gz", {0, 0, 0.f}}};  // An archive is not read
    Board boards[] = {Board(Platform::RVC2), Board(Platform::RVC4)};
    for(const auto& [name, media] : sources)
        for(auto user : {std::tuple{0, 0}, {200, 100}, {0, 100}, {200, 0}})
            for(float fps : {0.f, 20.f})
                for(const auto& board : boards) {
                    dai::Pipeline p(false);
                    const auto replay = p.create<dai::node::ReplayVideo>();
                    replay->setReplayVideoFile(folder / name);
                    if(user != std::tuple{0, 0}) replay->setSize(user);
                    if(fps > 0) replay->setFps(fps);
                    const auto camera = p.create<Camera>(board.device);
                    auto [width, height, rate] = media;
                    if(std::get<0>(user) > 0 && std::get<1>(user) > 0) std::tie(width, height) = user;
                    const auto text = refusal([&] { camera->build(Socket::CAM_A, *replay); });
                    CAPTURE(name, user, fps, text);
                    REQUIRE(text.empty() == (width > 0));
                    if(!text.empty()) continue;
                    CHECK(std::tuple(camera->properties.mockIspWidth, camera->properties.mockIspHeight) == std::tuple(width, height));
                    CHECK(camera->properties.mockIspFps == (fps > 0 ? fps : rate > 0 ? rate : 30));
                    CHECK(replay->getOutFrameType() == (board.rvc4() ? dai::ImgFrame::Type::NV12 : dai::ImgFrame::Type::YUV420p));
                    REQUIRE(replay->out.getConnections().size() == 1);
                    CHECK(replay->out.getConnections()[0].in == &camera->mockIsp);
                }
    dai::Pipeline p(false);
    CHECK_THAT(refusal([&] { p.create<Camera>(boards[0].device)->build(*p.create<dai::node::ReplayVideo>()); }), ContainsSubstring("path not set"));
    std::filesystem::remove_all(folder);
}

TEST_CASE("StereoDepth makes the two cameras of the first pair") {
    Board board(Platform::RVC2);
    dai::Pipeline p(false);
    p.create<StereoDepth>(board.device)->build(false);
    CHECK(p.getAllNodes().size() == 1);
    const auto stereo = p.create<StereoDepth>(board.device)->build(true, StereoDepth::PresetMode::FACE, {320, 200}, 12.f);
    std::set<Socket> sockets;
    for(const auto& node : p.getAllNodes())
        if(const auto camera = std::dynamic_pointer_cast<Camera>(node)) {
            sockets.insert(camera->getBoardSocket());
            CHECK(Size{camera->getMaxRequestedWidth(), camera->getMaxRequestedHeight()} == Size{320, 200});
            CHECK(camera->getMaxRequestedFps() == 12);
            const auto links = camera->getOutputRef("dynamicOutputs", "0")->getConnections();
            REQUIRE(links.size() == 1);
            CHECK(links[0].in == (camera->getBoardSocket() == Socket::CAM_B ? &stereo->left : &stereo->right));
        }
    CHECK(sockets == std::set{Socket::CAM_B, Socket::CAM_C});
}

TEST_CASE("a sensor of one device does not block the same socket of another device") {
    Board boards[2];
    dai::Pipeline p(false);
    for(auto& board : boards) {
        board.setFeatures({FakeCamera::sensor(Socket::CAM_D, Sensor::TOF, {{1344, 7244}}), FakeCamera::sensor(Socket::CAM_E, Sensor::THERMAL, {{256, 192}})});
        CHECK(refusal([&] { p.create<Thermal>(board.device)->build(); }) == "");
        CHECK(refusal([&] { p.create<ToF>(board.device)->build(); }) == "");
    }
}
