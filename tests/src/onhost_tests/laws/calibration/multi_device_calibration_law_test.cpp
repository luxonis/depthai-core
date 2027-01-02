#include "../../../helpers/fake_camera.hpp"
#include "rig.hpp"
using namespace std::chrono_literals;
using Control = dai::beta::MultiDeviceCalibrationControl;
using Result = dai::beta::MultiDeviceCalibrationResult;
using Id = std::pair<std::string, S>;
using Image = std::shared_ptr<dai::ImgFrame>;

namespace {
constexpr int W = 640, H = 400;

Mat3 matrixOf(const cv::Matx33d& k) {
    Mat3 matrix;
    for(int i = 0; i < 9; ++i) matrix[static_cast<size_t>(i / 3)][static_cast<size_t>(i % 3)] = static_cast<float>(k(i / 3, i % 3));
    return matrix;
}
struct Scene {
    struct Plane {
        double depth;
        cv::Mat texture, mask;
    };
    static constexpr int WIDTH = 900, HEIGHT = 560, TILE = 100, PIXELS_PER_UNIT = 400;
    std::vector<Plane> planes;
    explicit Scene(Rand& r) {
        for(const double depth : {200., 120., 60.}) {
            const bool background = planes.empty();
            cv::Mat texture(HEIGHT, WIDTH, CV_32F, cv::Scalar(0)), mask(texture.size(), CV_8U, cv::Scalar(background ? 255 : 0)), layer;
            for(const int cell : {6, 12, 24, 48}) {
                cv::resize(randomImage(r, WIDTH / cell, HEIGHT / cell), layer, texture.size(), 0, 0, cv::INTER_CUBIC);
                layer.convertTo(layer, CV_32F, 0.2);
                texture += layer;
            }
            texture.convertTo(texture, CV_8U);
            for(int i = static_cast<int>(planes.size()); i < 45 && !background; i += 3) mask(cv::Rect(TILE * (i % 9) + 10, TILE * (i / 9) + 10, 80, 80)) = 255;
            planes.push_back({depth, texture, mask});
        }
    }
    Image view(const cv::Matx33d& k, const D4& camera) const {
        cv::Mat image;
        const cv::Matx33d turn = camera.get_minor<3, 3>(0, 0);
        for(const auto& [depth, texture, mask] : planes) {
            const double z = depth - camera(2, 3);
            const cv::Matx33d onPlane(z, 0, camera(0, 3), 0, z, camera(1, 3), 0, 0, depth);
            const cv::Matx33d toTexture = cv::Matx33d(PIXELS_PER_UNIT, 0, WIDTH / 2., 0, PIXELS_PER_UNIT, HEIGHT / 2., 0, 0, 1) * onPlane * turn * k.inv();
            cv::Mat layer, visible;
            cv::warpPerspective(texture, layer, toTexture, {W, H}, cv::INTER_LINEAR | cv::WARP_INVERSE_MAP);
            cv::warpPerspective(mask, visible, toTexture, {W, H}, cv::INTER_NEAREST | cv::WARP_INVERSE_MAP);
            layer.copyTo(image, visible);
        }
        const auto f = frameOf(image);
        f->transformation = dai::ImgTransformation(W, H, matrixOf(k), dai::CameraModel::Perspective, std::vector<float>(14));
        return f;
    }
};

struct Source : dai::node::CustomThreadedNode<Source> {
    OutputMap out{*this, "out", {"", "", {{{dai::DatatypeEnum::ImgFrame, true}}}}};
    void run() override {}
};
dai::MultiDeviceExtrinsics edge(const Id& from, const Id& to, const D4& pose = D4::eye()) {
    dai::MultiDeviceExtrinsics e{from.first, from.second, linkOf({pose, pose}, to.second)};
    e.extrinsics.toDeviceId = to.first;
    return e;
}

struct Bench {
    HostPipeline p;
    std::shared_ptr<dai::beta::node::MultiDeviceCalibration> node = p.create<dai::beta::node::MultiDeviceCalibration>();
    std::shared_ptr<Source> source = p.create<Source>();
    std::map<Id, Image> images;
    std::shared_ptr<dai::InputQueue> control = node->inputControl.createInputQueue();
    std::shared_ptr<dai::MessageQueue> results = node->calibrationOutput.createOutputQueue(), groups = node->sync->out.createOutputQueue();
    std::weak_ptr<dai::Buffer> lastImage;
    int shots = 0;
    dai::Node::Output& output(const Id& id) {
        return source->out[id.first + dai::toString(id.second)];
    }
    void add(const Id& id, const Image& image = std::make_shared<dai::ImgFrame>()) {
        node->addCamera(id.first, id.second, output(id));
        images[id] = image;
    }
    void shoot(const std::shared_ptr<dai::Buffer>& instead = nullptr) {
        ++shots;
        for(const auto& [id, image] : images) {
            const auto message = instead ? instead : std::make_shared<dai::ImgFrame>(*image);
            message->setTimestamp(std::chrono::steady_clock::time_point(shots * 1s));
            lastImage = message;
            output(id).send(message);
        }
        bool timedOut = false;
        groups->get(20s, timedOut);
        REQUIRE_FALSE(timedOut);
    }
    bool isReleasedByNode() const {
        return lastImage.expired();
    }
    void start() {
        p.start();
        control->send(Control::start());
    }
    std::shared_ptr<Result> result() {
        bool timedOut = false;
        const auto got = results->get<Result>(20s, timedOut);
        REQUIRE(got);
        return got;
    }
};

struct Rig {
    std::map<Id, D4> pose;
    std::map<std::string, S> origin = {{"b", S::CAM_A}, {"c", S::CAM_B}, {"a", S::CAM_C}};
    std::map<Id, cv::Matx33d> lens;
    std::map<std::string, dai::CalibrationHandler> calibration;
    Scene scene;
    explicit Rig(Rand& r) : scene(r) {
        const auto close = [&](double degrees, const cv::Vec3d& at) {
            const cv::Vec3d axis{r.real(-1, 1), r.real(-1, 1), r.real(-1, 1)};
            return rigid(cv::normalize(axis) * (degrees * CV_PI / 180), at);
        };
        for(const auto& [device, root] : origin) {
            const double middle = device == "a" ? 12 : device == "b" ? -12 : 0;
            const cv::Vec3d at{middle + r.real(-4, 4), r.real(-10, 10), r.real(-3, 3)};
            const D4 body = close(3, at);
            S parent = S::AUTO;
            for(const S s : {root, S::CAM_A, S::CAM_B, S::CAM_C}) {
                if(pose.count({device, s})) continue;
                const cv::Matx33d k{r.real(380, 420), 0, r.real(300, 340), 0, r.real(420, 460), r.real(180, 220), 0, 0, 1};
                const D4 camera = s == S::CAM_A ? body * close(40, {10, 20, -10}) : body * close(1, {s == S::CAM_B ? 0. : 7.5, 0, 0});
                pose[{device, s}] = camera;
                const D4 link = parent == S::AUTO ? D4::eye() : D4(pose[{device, parent}].inv() * camera);
                Rows rows;
                for(const auto& row : matrixOf(k)) rows.emplace_back(row.begin(), row.end());
                calibration[device].setCameraIntrinsics(s, rows, W, H);
                calibration[device].setCameraExtrinsics(s, parent, rotationOf(link), translationOf(link));
                lens[{device, s}] = k;
                parent = s;
            }
        }
    }
    D4 between(const Id& from, const Id& to) const {
        return pose.at(to).inv() * pose.at(from);
    }
    void setup(Bench& b, const std::vector<Id>& cameras) const {
        for(const auto& id : cameras) b.add(id, scene.view(lens.at(id), pose.at(id)));
        for(const auto& [device, c] : calibration) b.node->setDeviceCalibration(device, c);
    }
    void check(const Result& result, size_t devices) const {
        constexpr double TWO_PIXELS_AT_60_CM = 2 * 60. / 440;
        CAPTURE(result.info);
        REQUIRE((result.passed && result.graph));
        CHECK((result.info.empty() && result.dataConfidence > 0 && result.dataConfidence <= 1 && result.sampsonError > 0));
        CHECK(result.graph->size() == devices - 1);
        for(const auto& e : *result.graph) {
            const Id from{e.fromDeviceId, origin.at(e.fromDeviceId)}, to{"a", origin.at("a")};
            CHECK((e.fromSocket == from.second && e.extrinsics.toDeviceId == to.first && e.extrinsics.toCameraSocket == to.second));
            CHECK(poseError(dai::matrix::toVecMatrix4x4(e.extrinsics.getTransformationMatrix(false, Unit::CENTIMETER)), between(from, to))
                  < TWO_PIXELS_AT_60_CM);
        }
    }
};
}  // namespace

TEST_CASE(
    "the calibration node finds the true pose of a device after sampleCount groups with the last known distance and the last guess, and a stop forgets the "
    "groups") {
    Rand r(1);
    const Rig rig(r);
    const Id a{"a", S::CAM_C}, b{"b", S::CAM_C};
    Bench bench;
    rig.setup(bench, {b, a});
    const float distance = static_cast<float>(cv::norm(cv::Vec3d(rig.between(a, b)(0, 3), rig.between(a, b)(1, 3), rig.between(a, b)(2, 3))));
    for(const float wrong : {3.f, 2.f}) bench.node->setKnownDistance("a", S::CAM_C, "b", S::CAM_C, wrong * distance);
    bench.node->setKnownDistance("b", S::CAM_C, "a", S::CAM_C, distance / 30.48f, Unit::FOOT);
    const Id from{"b", S::CAM_B}, to{"a", S::CAM_A};
    for(const S missing : {S::CAM_I, S::CAM_J}) bench.node->setInitialGuess(edge({"a", missing}, from));
    bench.node->setInitialGuesses(dai::beta::MultiDeviceCalibrationHandler({edge(from, to, rig.between(from, to))}));
    bench.node->setSampleCount(2);
    bench.p.start();
    bench.control->send(Control::start());
    bench.shoot();
    REQUIRE(soon([&] { return bench.isReleasedByNode(); }));
    bench.control->send(Control::stop());
    const auto stopped = bench.result();
    CHECK((stopped->info == "stopped" && !stopped->passed && !stopped->graph));
    bench.control->send(Control::start());
    bench.shoot();
    REQUIRE(soon([&] { return bench.isReleasedByNode(); }));
    CHECK_FALSE(bench.results->has());
    bench.shoot();
    rig.check(*bench.result(), 2);
}

TEST_CASE("the calibration node finds three devices with guesses between any of their sockets, and a second stereo pair of a device replaces the first") {
    Rand r(61);
    const Rig rig(r);
    Bench bench;
    rig.setup(bench, {{"b", S::CAM_B}, {"b", S::CAM_C}, {"c", S::CAM_C}, {"a", S::CAM_C}});
    bench.node->setStereoPair("b", S::CAM_C, S::CAM_A);
    bench.node->setStereoPair("b", S::CAM_B, S::CAM_C);
    const Id a{"a", S::CAM_A}, b{"b", S::CAM_B}, c{"c", S::CAM_A};
    bench.node->setInitialGuesses({edge(a, b, rig.between(a, b)), edge(b, c, rig.between(b, c))});
    bench.node->setSampleCount(1);
    bench.start();
    bench.shoot();
    rig.check(*bench.result(), 3);
}

TEST_CASE("each command and image moves the calibration node as its state table says, and a setting is refused when the node is not idle") {
    Rand r(1);
    Bench b;
    const Id a{"a", S::CAM_A}, c{"c", S::CAM_A};
    for(const auto& id : {a, c}) b.add(id, frameOf(cv::Mat(8, 8, CV_8U)));
    b.node->setDeviceCalibration("a", {});
    const std::vector<std::function<void()>> settings = {[&] { b.node->setSampleCount(4); },
                                                         [&] { b.node->setKnownDistance("a", S::CAM_A, "c", S::CAM_A, 1); },
                                                         [&] { b.node->setInitialGuess(edge(a, c)); },
                                                         [&] { b.node->setStereoPair("a", S::CAM_A, S::CAM_B); },
                                                         [&] { b.node->setDeviceCalibration("a", {}); },
                                                         [&] { b.node->addCamera("a", S::CAM_A, b.source->out["again"]); }};
    const auto refused = [](const std::function<void()>& set) {
        try {
            set();
        } catch(const std::exception& e) {
            return std::string(e.what()).find("unless the node is idle") != std::string::npos;
        }
        return false;
    };
    b.p.start();
    enum { IDLE, COLLECTING, COMPLETE } state = IDLE;
    enum Event { START, STOP, RESET, NO_COMMAND, NO_IMAGES, IMAGES };
    std::deque<bool> waiting;
    int failed = 0, stopped = 0;
    const std::array<Event, 6> first = {START, IMAGES, RESET, START, NO_IMAGES, STOP};
    for(size_t i = 0; i < 150; ++i) {
        const Event event =
            i < first.size() ? first[i] : std::array{START, START, START, STOP, STOP, STOP, RESET, RESET, NO_COMMAND, NO_IMAGES, IMAGES}[r.g() % 11];
        std::string expected;
        if(event == START) b.control->send(Control::start());
        if(event == STOP) b.control->send(Control::stop());
        if(event == RESET) b.control->send(Control::reset());
        if(event == NO_COMMAND) b.control->send(std::make_shared<Control>());
        if(event == NO_IMAGES || event == IMAGES) {
            b.shoot(event == NO_IMAGES ? std::make_shared<dai::Buffer>() : nullptr);
            waiting.push_back(event == IMAGES);
            if(waiting.size() > 2) waiting.pop_front();
        }
        if(event == START && state == IDLE) state = COLLECTING;
        if(event == STOP && state == COLLECTING) state = IDLE, expected = "stopped", ++stopped;
        if(event == RESET) state = IDLE;
        for(; state == COLLECTING && !waiting.empty(); waiting.pop_front())
            if(waiting.front()) state = COMPLETE, expected = "no explicit or live calibration is available for device c", ++failed;
        CAPTURE(i, event, state);
        CHECK(soon([&] { return b.node->inputControl.getSize() == 0 && refused(settings[0]) == (state != IDLE); }));
        if(!expected.empty()) REQUIRE(b.result()->info == expected);
        for(const auto& set : settings) CHECK(refused(set) == (state != IDLE));
    }
    CHECK(b.results->tryGetAll().empty());
    CHECK((failed > 0 && stopped > 0));
}

TEST_CASE("a setup that cannot be calibrated gives one result that names the reason") {
    const Id a{"a", S::CAM_A}, b{"b", S::CAM_B};
    const auto calibration = [](S from, S to) {
        dai::EepromData data;
        data.cameraData[to];
        if(from != to) data.cameraData[from].extrinsics = dai::Extrinsics(IDENTITY, {1, 0, 0}, to);
        return dai::CalibrationHandler(data);
    };
    using Setup = std::function<void(Bench&)>;
    const auto with = [](const std::vector<Id>& cameras, const std::function<void(dai::beta::node::MultiDeviceCalibration&)>& set = nullptr) -> Setup {
        return [=](Bench& x) {
            for(const auto& id : cameras) x.add(id);
            if(set) set(*x.node);
        };
    };
    const std::vector<std::pair<Setup, std::string>> rows = {
        {with({a}), "at least two cameras on two devices"},
        {with({a, {"a", S::CAM_B}}), "at least two cameras on two devices"},
        {with({a, {"c", S::CAM_A}}), "calibration is available for device c"},
        {with({a, {"b", S::CAM_C}}), "local calibration origin for b/CAM_C"},
        {with({a, b}, [&](auto& n) { n.setDeviceCalibration("b", calibration(S::CAM_B, static_cast<S>(99))); }),
         "b has no concrete local calibration origin for CAM_B"},
        {with({a, b}, [&](auto& n) { n.setInitialGuesses({edge(a, {"c", S::CAM_A}), edge(a, b)}); }), "a -> c references a device without"},
        {with({a, b}, [&](auto& n) { n.setInitialGuess(edge({"a", S::CAM_D}, b)); }), "a/CAM_D -> b/CAM_B uses a socket unknown"},
        {with({a, b}, [](auto& n) { n.setKnownDistance("a", S::CAM_B, "b", S::CAM_B, 1); }), "known-distance endpoints"},
        {with({a, b}, [](auto& n) { n.setStereoPair("a", S::CAM_A, S::CAM_B); }), "stereo-pair endpoints must both be registered cameras on device a"},
        {with({a, b}, [](auto& n) { n.setStereoPair("b", S::CAM_A, S::CAM_B); }), "stereo-pair endpoints must both be registered cameras on device b"},
        {with({a, b}), "DynamicCalibration failed: "}};
    for(const auto& [setup, reason] : rows) {
        CAPTURE(reason);
        Bench x;
        x.node->setDeviceCalibration("a", calibration(S::CAM_A, S::CAM_A));
        x.node->setDeviceCalibration("b", calibration(S::CAM_B, S::CAM_A));
        x.node->setSampleCount(1);
        setup(x);
        for(auto& [id, image] : x.images) {
            image = frameOf(cv::Mat(H, W, CV_8U, cv::Scalar(9)));
            image->transformation =
                dai::ImgTransformation(W, H, {{{400, 0, 320}, {0, 400, 200}, {0, 0, 1}}}, dai::CameraModel::Perspective, std::vector<float>(14));
        }
        x.start();
        x.shoot();
        const auto result = x.result();
        CHECK_THAT(result->info, ContainsSubstring(reason));
        CHECK((!result->passed && !result->graph));
    }
}

TEST_CASE("the calibration node takes each real socket and refuses a camera, a pair, a distance and a guess without a meaning by name") {
    Bench b;
    auto& node = *b.node;
    const std::vector<std::pair<std::function<void()>, std::string>> rows = {{[&] { b.add({"a", S::CAM_A}); }, "(a, CAM_A) was already registered"},
                                                                             {[&] { b.add({"", S::CAM_A}); }, "must not be empty"},
                                                                             {[&] { b.add({"c", S::AUTO}); }, "must be concrete"},
                                                                             {[&] { node.addCamera(b.source->out["x"]); }, "output of a Camera node"},
                                                                             {[&] { node.setSampleCount(0); }, "at least 1"},
                                                                             {[&] { node.setDeviceCalibration("", {}); }, "non-empty device ID"},
                                                                             {[&] { node.setStereoPair("", S::CAM_B, S::CAM_C); }, "must not be empty"},
                                                                             {[&] { node.setStereoPair("a", S::AUTO, S::CAM_C); }, "must be concrete"},
                                                                             {[&] { node.setStereoPair("a", S::CAM_B, S::AUTO); }, "must be concrete"},
                                                                             {[&] { node.setStereoPair("a", S::CAM_B, S::CAM_B); }, "two different sockets"}};
    b.add({"a", S::CAM_A});
    for(const auto& [call, word] : rows) CHECK_THROWS_WITH(call(), ContainsSubstring(word));
    CHECK((node.inputs.size() == 1 && node.getSampleCount() == 10));

    for(int s = static_cast<int>(S::AUTO) - 1; s <= static_cast<int>(S::CBA) + 1; ++s) {
        const S socket = static_cast<S>(s);
        const bool real = socket >= S::CAM_A && socket <= S::CBA;
        for(const auto& [from, to] : {std::pair{socket, S::CAM_A}, {S::CAM_A, socket}}) {
            CAPTURE(s, from);
            const auto guess = edge({"a", from}, {"b", to});
            const std::array<std::function<void()>, 3> calls = {[&, from = from, to = to] { node.setKnownDistance("a", from, "b", to, 1); },
                                                                [&] { node.setInitialGuess(guess); },
                                                                [&] { dai::beta::MultiDeviceCalibrationHandler({guess}); }};
            for(const auto& call : calls) {
                if(real)
                    CHECK_NOTHROW(call());
                else
                    CHECK_THROWS_WITH(call(), ContainsSubstring("must be concrete"));
            }
        }
    }
    const auto distance = [&](const std::string& from, const std::string& to, float length, Unit unit) {
        node.setKnownDistance(from, S::CAM_A, to, S::CAM_B, length, unit);
    };
    CHECK_NOTHROW(distance("a", "b", 0.1f, Unit::METER));
    CHECK_THROWS_WITH(distance("a", "a", 1, Unit::METER), ContainsSubstring("different devices"));
    CHECK_THROWS_WITH(distance("", "b", 1, Unit::METER), ContainsSubstring("must not be empty"));
    CHECK_THROWS_WITH(distance("a", "", 1, Unit::METER), ContainsSubstring("must not be empty"));
    CHECK_THROWS_WITH(distance("a", "b", 1, Unit::CUSTOM), ContainsSubstring("CUSTOM"));
    for(const float length : {0.f, -1.f, NAN, INFINITY}) CHECK_THROWS_WITH(distance("a", "b", length, Unit::METER), ContainsSubstring("finite and positive"));
    const std::vector<std::pair<std::function<void(dai::MultiDeviceExtrinsics&)>, std::string>> guesses = {
        {[](auto& g) { g.fromDeviceId = ""; }, "needs fromDeviceId"},
        {[](auto& g) { g.extrinsics.toDeviceId = ""; }, "extrinsics.toDeviceId"},
        {[](auto& g) { g.extrinsics.toDeviceId = "a"; }, "different devices"},
        {[](auto& g) { g.extrinsics.translation.x = NAN; }, "translation must be finite"},
        {[](auto& g) { g.extrinsics.lengthUnit = Unit::CUSTOM; }, "CUSTOM"},
        {[](auto& g) { g.extrinsics.rotationMatrix[0][0] = -1; }, "initial guess rotation"}};
    for(const auto& [change, word] : guesses) {
        auto guess = edge({"a", S::CAM_A}, {"b", S::CAM_B});
        change(guess);
        CHECK_THROWS_WITH(node.setInitialGuess(guess), ContainsSubstring(word));
    }
}

TEST_CASE("a camera of a connected device brings its identity, and its calibration is used when there is no explicit one") {
    dai::EepromData data;
    data.cameraData[static_cast<S>(99)];
    data.cameraData[S::CAM_B].extrinsics = dai::Extrinsics(IDENTITY, {1, 0, 0}, static_cast<S>(99));
    const dai::CalibrationHandler live(data);
    for(const auto& [given, byNode] : {std::pair{false, false}, {false, true}, {true, true}}) {
        CAPTURE(given, byNode);
        FakeCamera camera;
        camera.on("getConnectedCameraFeatures", std::vector{FakeCamera::sensor(S::CAM_B, dai::CameraSensorType::MONO, {{W, H}})});
        camera.setCalibration(live);
        dai::Pipeline p(std::make_shared<dai::Device>(camera.info()));
        const auto node = p.create<dai::beta::node::MultiDeviceCalibration>();
        const auto source = p.create<Source>();
        dai::Node::Output* out = byNode ? p.create<dai::node::Camera>()->build(S::CAM_B)->requestOutput({W, H}) : nullptr;
        if(byNode)
            node->addCamera(*out);
        else
            node->addCamera(camera.id, S::CAM_B, source->out["live"]);
        node->addCamera("a", S::CAM_A, source->out["a"]);
        node->setDeviceCalibration("a", live);
        if(given) node->setDeviceCalibration(camera.id, {});
        const auto control = node->inputControl.createInputQueue();
        const auto results = node->calibrationOutput.createOutputQueue();
        p.start();
        control->send(Control::start());
        const auto frame = frameOf(cv::Mat(H, W, CV_8U));
        frame->setTimestamp(std::chrono::steady_clock::now());
        source->out["a"].send(frame);
        if(byNode)
            camera.send("__x_" + std::to_string(out->getParent().id) + "_" + out->getGroup() + "_" + out->getName(), frame);
        else
            source->out["live"].send(frame);
        bool timedOut = false;
        const auto result = results->get<Result>(20s, timedOut);
        REQUIRE(result);
        CHECK_THAT(result->info,
                   ContainsSubstring(given ? "cannot determine the local calibration origin for " + camera.id + "/CAM_B"
                                           : "device " + camera.id + " has no concrete local calibration origin for CAM_B"));
        p.stop();
        p.wait();
    }
}
