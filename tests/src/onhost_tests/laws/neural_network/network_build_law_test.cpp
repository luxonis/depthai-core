#include "../../../helpers/fake_camera.hpp"
#include "model_server.hpp"
#include "nn_archive_fixture.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::node::NeuralNetwork;
using dai::node::ReplayVideo;
using Type = dai::ImgFrame::Type;
using Mode = dai::ImgResizeMode;

namespace {
struct Bench {
    const bool rvc2;
    FakeCamera camera{rvc2 ? X_LINK_MYRIAD_X : X_LINK_RVC4};
    std::shared_ptr<dai::Device> device;
    std::unique_ptr<dai::Pipeline> p;
    std::shared_ptr<dai::node::Camera> source;
    explicit Bench(bool rvc2) : rvc2(rvc2) {
        const auto socket = dai::CameraBoardSocket::CAM_A;
        camera.on("getConnectedCameraFeatures", std::vector<dai::CameraFeatures>{FakeCamera::sensor(socket, dai::CameraSensorType::COLOR, {{1920, 1080}})});
        device = std::make_shared<dai::Device>(camera.info());
        p = std::make_unique<dai::Pipeline>(device);
        source = p->create<dai::node::Camera>()->build(socket);
    }
};
Bytes archiveFor(bool rvc2, const std::vector<json>& inputs) {
    return pack(filesOf(configOf(rvc2 ? "m.blob" : "m.dlc", inputs), rvc2 ? rvc2Blob() : Bytes{1}));
}
json picture(uint32_t w, uint32_t h, const json& type = nullptr, const json& mode = nullptr) {
    auto i = input("in", "NHWC", {1, h, w, 3});
    i["preprocessing"] = {{"dai_type", type}, {"resize_mode", mode}};
    return i;
}
}  // namespace

TEST_CASE("a network asks its source for pictures with the size and the type of its model, and with the rate and the resize mode of the call or of the model") {
    Bench s(GENERATE(false, true));
    Rand r(1);
    const std::pair<json, Type> types[] = {
        {nullptr, s.rvc2 ? Type::BGR888p : Type::BGR888i}, {"RGB888p", Type::RGB888p}, {"NV12", Type::NV12}, {"GRAY8", Type::GRAY8}};
    const std::pair<json, Mode> modes[] = {{nullptr, Mode::CROP}, {"STRETCH", Mode::STRETCH}, {"LETTERBOX", Mode::LETTERBOX}};
    for(int n = 0; n < 60; ++n) {
        CAPTURE(n);
        const auto w = static_cast<uint32_t>(r.integer(1, 4000)), h = static_cast<uint32_t>(r.integer(1, 4000));
        const auto& [typeText, type] = types[r.integer(0, 3)];
        const auto& [modeText, mode] = modes[r.integer(0, 2)];
        const auto archive = loaded(archiveFor(s.rvc2, {picture(w, h, typeText, modeText)}));
        const auto fps = r.integer(0, 1) ? std::optional(static_cast<float>(r.integer(1, 60))) : std::nullopt;
        const auto wish = r.integer(0, 1) ? std::optional(modes[r.integer(0, 2)].second) : std::nullopt;
        dai::ImgFrameCapability expected;
        if(fps) expected.fps.value = *fps;
        expected.resizeMode = wish.value_or(mode);
        const auto network = s.p->create<NeuralNetwork>();
        const int way = n % 4;
        if(way == 0) network->build(s.source, archive, fps, wish);
        if(way == 1) {
            expected.resizeMode = wish.value_or(Mode::CROP), expected.enableUndistortion = true;
            network->build(s.source, archive, expected);
        }
        expected.size.value = std::pair(w, h), expected.type = type;
        if(way < 2) CHECK(json(s.source->properties.outputRequests.back()) == json(expected));
        if(way == 2) {
            const auto replay = s.p->create<ReplayVideo>();
            const auto oldFps = replay->getFps();
            network->build(replay, archive, fps);
            CHECK((replay->getSize() == std::tuple(int(w), int(h)) && replay->getOutFrameType() == type && replay->getFps() == fps.value_or(oldFps)));
        }
        if(way == 3) network->build(s.p->create<NeuralNetwork>()->passthrough, archive);
        CHECK(network->input.isConnected());
        CHECK(network->getNNArchive().value().get().getInputSize() == std::pair(w, h));
    }
}

TEST_CASE("a network refuses a model that does not fit to its device or to its source") {
    Bench s(GENERATE(false, true));
    const std::pair<Bytes, std::string> refused[] = {{archiveFor(!s.rvc2, {picture(4, 5)}), s.rvc2 ? "Platform not supported" : "is for RVC2"},
                                                     {archiveFor(s.rvc2, {picture(4, 5), picture(4, 5)}), "multiple inputs"},
                                                     {archiveFor(s.rvc2, {input("in", nullptr, {1, 3, 4, 5})}), "Input height and width not specified"},
                                                     {archiveFor(s.rvc2, {picture(4, 5, "FOO")}), "Unsupported input type: FOO"}};
    for(const auto& [packed, error] : refused) {
        const auto archive = loaded(packed);
        CHECK_THROWS_WITH(s.p->create<NeuralNetwork>()->build(s.source, archive), ContainsSubstring(error));
    }
    const auto raw = loaded(archiveFor(s.rvc2, {picture(4, 5, "RAW10")}));
    CHECK_THROWS_WITH(s.p->create<NeuralNetwork>()->build(s.p->create<ReplayVideo>(), raw), ContainsSubstring("output type is not supported: RAW10"));

    const auto network = s.p->create<NeuralNetwork>();
    const dai::OpenVINO::Blob forRvc2(rvc2Blob()), forRvc3(rvc3Blob());
    if(s.rvc2) CHECK_NOTHROW(network->setBlob(forRvc2));
    if(!s.rvc2) CHECK_THROWS_WITH(network->setBlob(forRvc2), ContainsSubstring("is for RVC2, but the device is RVC4"));
    CHECK_THROWS_WITH(network->setBlob(forRvc3), ContainsSubstring("is for RVC3, but the device is " + std::string(s.rvc2 ? "RVC2" : "RVC4")));
    auto config = configOf("m.dlc");
    config["model"]["runtime_dependencies"] = runtimeDependencies("lib.so");
    auto files = filesOf(config);
    files.emplace_back("lib.so", Bytes{1}), files.emplace_back("dsp.so", Bytes{2});
    const auto withLibraries = loaded(pack(files));
    if(s.rvc2) CHECK_THROWS_WITH(network->setNNArchive(withLibraries), ContainsSubstring("runtime dependencies require RVC4"));
    if(!s.rvc2) CHECK_NOTHROW(network->setNNArchive(withLibraries));
}

TEST_CASE("a model of the zoo is the one for the platform of the description, or else of the device") {
    Bench s(GENERATE(false, true));
    ModelServer hub;
    dai::modelzoo::setDefaultCachePath(hub.folder / "cache");
    const auto packed = archiveFor(s.rvc2, {picture(4, 5)});
    hub.versionAndContent["id"] = {1, std::string(packed.begin(), packed.end())};
    dai::NNModelDescription named, complete;
    named.model = complete.model = "id", complete.platform = "OTHER";
    const std::string own = s.rvc2 ? "RVC2" : "RVC4";
    const std::pair<NeuralNetwork::Model, std::string> models[] = {{"id", own}, {named, own}, {complete, "OTHER"}};
    const auto check = [&](const std::shared_ptr<NeuralNetwork>& n, const std::string& platform) {
        CHECK(hub.platform == platform);
        REQUIRE(n->getNNArchive());
        CHECK(n->getNNArchive()->get().getInputSize() == std::pair(4u, 5u));
    };
    for(const auto& [model, platform] : models) {
        hub.suffix = ".tar";
        const auto network = s.p->create<NeuralNetwork>(), set = s.p->create<NeuralNetwork>();
        check(network->build(s.source, model), platform);
        if(const auto* d = std::get_if<dai::NNModelDescription>(&model)) set->setFromModelZoo(*d, false), check(set, platform);
        ++hub.versionAndContent["id"].first;
        hub.suffix = ".dlc";
        CHECK_THROWS_WITH(s.p->create<NeuralNetwork>()->build(s.source, model), ContainsSubstring("not NNArchive"));
        ++hub.versionAndContent["id"].first;
    }
    const auto alone = NeuralNetwork::create(std::shared_ptr<dai::Device>{});
    CHECK_THROWS_WITH(alone->build(s.source, "id"), ContainsSubstring("Device is not set"));
    CHECK_THROWS_WITH(alone->setFromModelZoo(named), ContainsSubstring("Device is not set"));
}
