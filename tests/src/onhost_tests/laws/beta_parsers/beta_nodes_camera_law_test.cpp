#include <httplib.h>

#include <future>

#include "../../../helpers/fake_camera.hpp"
#include "parser_archive.hpp"
using Catch::Matchers::ContainsSubstring;

struct Hub {  // The model zoo: the model S is the file S
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / ("dai-law-hub-" + std::to_string(std::random_device{}()));
    std::string platform;  // Of the last request
    httplib::Server server;
    std::future<bool> listener;
    Hub() {
        const auto url = "http://127.0.0.1:" + std::to_string(server.bind_to_any_port("127.0.0.1"));
        std::filesystem::create_directories(folder);
        server.set_mount_point("/files", folder.string());
        server.Get("/health", [](const httplib::Request&, httplib::Response&) {});
        server.Get("/download", [this, url](const httplib::Request& q, httplib::Response& r) {
            platform = q.get_param_value("platform");
            r.set_content(Json{{"hash", "h"}, {"download_links", {url + "/files/" + q.get_param_value("slug")}}}.dump(), "application/json");
        });
        listener = std::async(std::launch::async, [this] { return server.listen_after_bind(); });
        server.wait_until_ready();
        for(const auto* name : {"DEPTHAI_ZOO_CACHE_PATH", "DEPTHAI_ZOO_INTERNET_CHECK"}) unsetenv(name);  // They are stronger than the settings below
        dai::modelzoo::setHealthEndpoint(url + "/health");
        dai::modelzoo::setDownloadEndpoint(url + "/download");
        dai::modelzoo::setDefaultCachePath(folder / "cache");
    }
    ~Hub() {
        server.stop();
        std::filesystem::remove_all(folder);
    }
};
// f(shared_ptr of the node class, outputs of the smallest head, metadata of the smallest head)
template <class F>
static void eachParser(F f) {
    const std::vector<std::string> one{"a"};
    f(std::shared_ptr<node::ClassificationParser>(), one, Json{{"is_softmax", false}});
    f(std::shared_ptr<node::ClassificationSequenceParser>(), one, Json{{"is_softmax", false}});
    f(std::shared_ptr<node::EmbeddingsParser>(), one, Json::object());
    f(std::shared_ptr<node::RegressionParser>(), one, Json::object());
    f(std::shared_ptr<node::ImageOutputParser>(), one, Json{{"output_is_bgr", true}});
    f(std::shared_ptr<node::MapOutputParser>(), one, Json{{"min_max_scaling", true}});
    f(std::shared_ptr<node::KeypointParser>(), one, Json{{"n_keypoints", 2}});
    f(std::shared_ptr<node::SuperAnimalParser>(), one, Json{{"n_keypoints", 2}});
    f(std::shared_ptr<node::HRNetParser>(), one, Json{{"score_threshold", .25}});
    f(std::shared_ptr<node::PPTextDetectionParser>(), one, Json{{"max_det", 5}});
    f(std::shared_ptr<node::LaneDetectionParser>(), one, Json{{"griding_num", 100}});
    f(std::shared_ptr<node::FastSAMParser>(), {"1_yolo", "1_masks"}, Json{{"mask_conf", .75}});
    f(std::shared_ptr<node::MPPalmDetectionParser>(), {"a", "b"}, Json{{"scale", 128}});
    f(std::shared_ptr<node::MLSDParser>(), {"tpMap", "heat"}, Json{{"topk_n", 9}});
    f(std::shared_ptr<node::RFDETRParser>(), {"a", "b"}, Json{{"max_det", 5}});
    f(std::shared_ptr<node::SCRFDParser>(), {"score_8", "bbox_8", "kps_8"}, Json{{"num_anchors", 3}});
    f(std::shared_ptr<node::YuNetParser>(), {"loc", "conf", "iou"}, Json{{"max_det", 5}});
    f(std::shared_ptr<node::XFeatMonoParser>(), {"feats", "keypoints", "heatmaps"}, Json{{"max_keypoints", 9}});
    f(std::shared_ptr<node::XFeatStereoParser>(), {"feats", "keypoints", "heatmaps"}, Json{{"max_keypoints", 9}});
}
template <class Node>
constexpr bool STEREO = std::is_same_v<Node, node::XFeatStereoParser>;

TEST_CASE(
    "build() with an archive, a head or a model of the zoo gives the settings of the archive and connects the input, and the parser runs on the camera when "
    "there is one") {
    Hub hub;
    std::ofstream(hub.folder / "weights.dlc") << "x";
    FakeCamera camera;
    dai::Pipeline host(false), rvc4(std::make_shared<dai::Device>(camera.info()));
    eachParser([&](auto kind, const std::vector<std::string>& outputs, const Json& metadata) {
        using Node = typename decltype(kind)::element_type;
        INFO(Node::NAME);
        const auto file = std::string(Node::NAME) + ".tar.xz";
        writeArchive(hub.folder / file, Json::array({{{"parser", Node::NAME}, {"outputs", outputs}, {"metadata", metadata}}}), {{"NCHW", {1, 3, 96, 160}}});
        const dai::NNArchive archive(hub.folder / file);
        const auto head = headOf(Node::NAME, outputs, metadata);
        const auto fromArchive = host.create<Node>(), fromHead = host.create<Node>();
        fromArchive->setNNArchive(archive), fromHead->setNNArchiveHead(head);
        const auto check = [&](dai::Pipeline& p, const auto& model, const std::shared_ptr<Node>& expected) {
            using Links = std::set<std::pair<int64_t, std::string>>;
            const auto a = p.create<node::EmbeddingsParser>(), b = p.create<node::EmbeddingsParser>();
            const auto parser = p.create<Node>();
            Links links{{a->id, "input"}}, got;
            std::shared_ptr<Node> built;
            if constexpr(STEREO<Node>) {
                built = parser->build(a->out, b->out, model);
                links = {{a->id, "referenceInput"}, {b->id, "targetInput"}};
            } else {
                built = parser->build(a->out, model);
            }
            CHECK(built == parser);
            CHECK(parser->runOnHost() == (&p == &host));
            const auto schema = p.getPipelineSchema();
            for(const auto& c : schema.connections)
                if(c.node2Id == parser->id) got.emplace(c.node1Id, c.node2Input);
            CHECK(got == links);
            CHECK((schema.nodes.at(parser->id).properties == host.getPipelineSchema().nodes.at(expected->id).properties));
        };
        check(host, archive, fromArchive);
        check(host, head, fromHead);
        dai::NNModelDescription model;
        model.model = file;
        check(rvc4, model, fromArchive);
        CHECK(hub.platform == "RVC4");
        CHECK_THROWS_WITH(check(host, model, fromArchive), ContainsSubstring("Device is not set"));
        model.platform = "RVC2";
        check(rvc4, model, fromArchive);
        CHECK(hub.platform == "RVC2");
        check(rvc4, file, fromArchive);
        CHECK(hub.platform == "RVC4");
        CHECK_THROWS_WITH(check(rvc4, std::string("weights.dlc"), fromArchive), ContainsSubstring("must be an NNArchive"));
    });
}

TEST_CASE("each parser moves to the host when the camera is an RVC2") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    std::vector<std::shared_ptr<dai::DeviceNode>> parsers;
    eachParser([&](auto kind, const std::vector<std::string>&, const Json&) { parsers.push_back(p.create<typename decltype(kind)::element_type>()); });
    p.build();
    CHECK(parsers.size() == 19);
    for(const auto& parser : parsers) {
        INFO(parser->getName());
        CHECK(parser->runOnHost());
    }
}

TEST_CASE("ImageOutputParser runs on the host of an RVC2 camera and gives the picture in BGR planes") {
    FakeCamera camera(X_LINK_MYRIAD_X);
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const auto parser = p.create<node::ImageOutputParser>();
    const bool bgr = GENERATE(false, true);
    parser->setBGROutput(bgr);
    const auto in = parser->input.createInputQueue();
    const auto out = parser->out.createOutputQueue();
    p.start();
    REQUIRE(parser->runOnHost());
    const unsigned w = 5, h = 4;
    Floats values(3 * w * h);  // 0 .. 59, so that the picture has the steps 255 / 59
    std::iota(values.begin(), values.end(), 0.f);
    in->send(nnData({{"t", {3, h, w}, values}}));
    bool timedOut = false;
    const auto frame = out->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
    REQUIRE(frame != nullptr);
    CHECK(frame->getType() == dai::ImgFrame::Type::BGR888p);
    CHECK((frame->getWidth() == w && frame->getHeight() == h && frame->getStride() == w));
    CHECK((frame->fb.p1Offset == 0 && frame->fb.p2Offset == w * h && frame->fb.p3Offset == 2 * w * h));
    REQUIRE(frame->getData().size() == values.size());
    for(unsigned i = 0; i < values.size(); ++i) {
        const unsigned plane = i / (w * h), from = (bgr ? plane : 2 - plane) * w * h + i % (w * h);
        CHECK(std::abs(frame->getData()[i] - values[from] * 255 / 59) <= 1);  // The node cuts the fraction
    }
}

using Socket = dai::CameraBoardSocket;
static std::vector<dai::CameraFeatures> sensors() {
    const auto MONO = dai::CameraSensorType::MONO, TOF = dai::CameraSensorType::TOF;
    return {FakeCamera::sensor(Socket::CAM_A, MONO, {{1920, 1080}}),
            FakeCamera::sensor(Socket::CAM_B, MONO, {{1280, 800}}),
            FakeCamera::sensor(Socket::CAM_C, MONO, {{1280, 800}}),
            FakeCamera::sensor(Socket::CAM_D, TOF, {{1344, 7244}})};
}
TEST_CASE("ToFStereoFusion joins the depth of the stereo cameras and of the ToF sensor for its network, at the given frame rate") {
    FakeCamera camera;
    camera.on("isNeuralDepthSupported", true);
    camera.on("getConnectedCameraFeatures", sensors());
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const auto left = p.create<dai::node::Camera>()->build(Socket::CAM_B), right = p.create<dai::node::Camera>()->build(Socket::CAM_C, std::nullopt, 15);
    const auto fusion = p.create<node::ToFStereoFusion>()->build(left, right, 15);
    using End = std::pair<int64_t, std::string>;
    std::map<End, End> source;
    for(const auto& c : p.getPipelineSchema().connections) source[{c.node2Id, c.node2Input}] = {c.node1Id, c.node1Output};
    const auto sync = source[{fusion->id, "syncedInputs"}].first;
    const auto stereo = fusion->neuralDepth->id, tof = fusion->tof->tofBaseNode.id, network = fusion->neuralNetwork->id;
    // The firmware reads these names: device/rvc4/src/pipeline/node/ToFStereoFusion/ToFStereoFusion.cpp
    CHECK((source[{sync, "neuralDepth"}] == End{stereo, "depth"} && source[{sync, "neuralConfidence"}] == End{stereo, "confidence"}));
    CHECK((source[{sync, "tofDepth"}] == End{tof, "depth"} && source[{sync, "tofConfidence"}] == End{tof, "confidence"}));
    CHECK((source[{network, "in"}] == End{fusion->id, "nnInput"} && source[{fusion->id, "nnDataInput"}] == End{network, "out"}));
    CHECK(fusion->neuralNetwork->properties.deviceModel.has_value());
    CHECK((fusion->tof->tofBaseNode.properties.fps == 15 && fusion->tof->tofBaseNode.getBoardSocket() == Socket::CAM_D));
    const std::pair<uint32_t, uint32_t> size = dai::node::NeuralDepth::getInputSize(fusion->neuralDepth->neuralNetwork->properties.deviceModel.value());
    for(const auto& user : {left, right}) {
        REQUIRE(user->properties.outputRequests.size() == 1);
        const auto& q = user->properties.outputRequests[0];
        CHECK((std::get<std::pair<uint32_t, uint32_t>>(*q.size.value) == size && std::get<float>(*q.fps.value) == 15));
    }
}
TEST_CASE("ToFStereoFusion refuses a wrong frame rate, a missing camera and cameras of different sizes") {
    FakeCamera camera;
    camera.on("isNeuralDepthSupported", true);
    camera.on("getConnectedCameraFeatures", sensors());
    dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
    const auto view = [&](Socket socket, std::optional<float> fps = {}) { return p.create<dai::node::Camera>()->build(socket, std::nullopt, fps); };
    const auto wide = view(Socket::CAM_A), left = view(Socket::CAM_B), slow = view(Socket::CAM_C, 14.9f);
    const auto fusion = p.create<node::ToFStereoFusion>();
    for(const float fps : {0.f, -1.f, NAN, INFINITY}) CHECK_THROWS_AS(fusion->build(left, left, fps), std::invalid_argument);
    CHECK_THROWS_AS(fusion->build(nullptr, left, 15), std::invalid_argument);
    CHECK_THROWS_AS(fusion->build(left, nullptr, 15), std::invalid_argument);
    CHECK_THROWS_AS(fusion->build(left, wide, 15), std::invalid_argument);
    CHECK_THROWS_AS(fusion->build(left, slow, 15), std::invalid_argument);
    CHECK_THROWS_AS(fusion->build(slow, left, 15), std::invalid_argument);
}
