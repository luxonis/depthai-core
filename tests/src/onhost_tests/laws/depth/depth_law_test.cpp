#include "board.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::node::Camera;
using dai::node::Depth;
using Alg = Depth::Algorithm;
using Preset = dai::node::StereoDepth::PresetMode;
using Pick = std::pair<Alg, Depth::Config>;

namespace {

struct Row {
    Alg algorithm;
    Depth::Config config;
    uint32_t width, height;
    float fps;
};
// What each algorithm can do, best quality first. NEURAL: https://docs.luxonis.com/overview/toplevel-features/depth/. The other rows: as in Depth.cpp
const std::vector<Row> depthTable = {
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_1248X780, 1248, 780, 20},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_1056X660, 1056, 660, 30},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_960X600, 960, 600, 38},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_864X540, 864, 540, 45},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_768X480, 768, 480, 60},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_576X360, 576, 360, 60},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_480X300, 480, 300, 60},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_384X240, 384, 240, 60},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_288X180, 288, 180, 60},
    {Alg::NEURAL, Zoo::NEURAL_DEPTH_192X120, 192, 120, 60},
    {Alg::NEURAL_ASSISTED_STEREO, std::monostate{}, 1280, 800, 60},
    {Alg::STEREO, Preset::DEFAULT, 1280, 1280, 16},
    {Alg::STEREO, Preset::FAST_ACCURACY, 1280, 1280, 30},
    {Alg::GPU_STEREO, std::monostate{}, 2592, 1944, 5},
    {Alg::GPU_STEREO, std::monostate{}, 1280, 800, 30},
    {Alg::GPU_STEREO, std::monostate{}, 640, 400, 55},
};
const std::map<Zoo, float> nasFps = {{Zoo::NEURAL_DEPTH_1248X780, 8.5f},
                                     {Zoo::NEURAL_DEPTH_1056X660, 12.5f},
                                     {Zoo::NEURAL_DEPTH_960X600, 14},
                                     {Zoo::NEURAL_DEPTH_864X540, 18},
                                     {Zoo::NEURAL_DEPTH_768X480, 22},
                                     {Zoo::NEURAL_DEPTH_576X360, 38},
                                     {Zoo::NEURAL_DEPTH_480X300, 56},
                                     {Zoo::NEURAL_DEPTH_384X240, 60},
                                     {Zoo::NEURAL_DEPTH_288X180, 60},
                                     {Zoo::NEURAL_DEPTH_192X120, 60}};

const Row& rowOf(const Pick& pick) {
    return *std::find_if(depthTable.begin(), depthTable.end(), [&](const Row& r) { return r.algorithm == pick.first && r.config == pick.second; });
}
float fpsOf(const Row& row, const Board& board) {
    return row.algorithm == Alg::NEURAL && !board.fastNeural ? nasFps.at(std::get<Zoo>(row.config)) : row.fps;
}
// NeuralDepth scales the image to the size of its model: between 1/sqrt(2) and sqrt(2) on each side, limits rounded down to a pixel
bool inBand(uint64_t side, uint64_t model) {
    return 2 * (side + 1) * (side + 1) > model * model && side * side <= 2 * model * model;
}
bool fits(const Row& row, Size s) {
    if(row.algorithm == Alg::NEURAL) return inBand(s.first, row.width) && inBand(s.second, row.height);
    return s.first <= row.width && s.second <= row.height && (row.algorithm != Alg::STEREO || s.first % 16 == 0);
}
float limitOf(Alg algorithm, Size size) {
    float limit = 0;
    for(const auto& row : depthTable)
        if(row.algorithm == algorithm && fits(row, size)) limit = std::max(limit, row.fps);
    return limit;
}
// NAS needs at least the size of its model, then the same shape with a width that is a multiple of 128 and a height that is a multiple of 4
Size nasCameraSize(Size s, const Depth::Config& config) {
    const auto& model = rowOf({Alg::NEURAL, std::holds_alternative<Zoo>(config) ? config : Zoo::NEURAL_DEPTH_384X240});
    const uint64_t w = std::max(s.first, model.width), h = std::max(s.second, model.height);
    uint32_t width = 128, height = 4;
    while(width < w) width += 128;
    while(height * w < h * width) height += 4;
    return {width, height};
}
bool nasFits(Size s, const Depth::Config& config = {}) {
    return limitOf(Alg::NEURAL_ASSISTED_STEREO, s) > 0 && limitOf(Alg::NEURAL_ASSISTED_STEREO, nasCameraSize(s, config)) > 0;
}

struct User {
    bool exists = false;
    std::optional<float> fps = std::nullopt;
    bool smallMode = false;
    std::vector<std::pair<Size, std::optional<float>>> outputs = {};
};
struct Request {
    Alg algorithm = Alg::AUTO;
    std::optional<Depth::Config> config = std::nullopt;
    std::optional<float> fps = std::nullopt;
    std::optional<Size> size = std::nullopt;
    std::optional<dai::StereoPair> pair = std::nullopt;
    User left = {}, right = {};
};
struct Wired {
    Pick pick;
    std::array<Size, 2> sizes;
    std::optional<float> fps;
};

template <typename T>
bool contains(const std::vector<T>& v, const T& x) {
    return std::find(v.begin(), v.end(), x) != v.end();
}
Size smaller(Size a, Size b) {
    return {std::min(a.first, b.first), std::min(a.second, b.second)};
}
const std::vector<dai::CameraSensorConfig>& modesOf(const Board& board, Socket socket) {
    return std::find_if(board.features.begin(), board.features.end(), [&](const auto& f) { return f.socket == socket; })->configs;
}

std::vector<Alg> supportedBy(const Board& board, const Hardware& h) {
    std::vector<Alg> all;
    if(h.calibrated) all = {Alg::STEREO};
    if(h.tof) all.push_back(Alg::TOF);
    if(!board.rvc4() || !h.calibrated) return all;
    if(h.gpu) all.push_back(Alg::GPU_STEREO);
    if(h.models.size() < 4) return all;
    all.insert(all.end(), {Alg::NEURAL, Alg::NEURAL_ASSISTED_STEREO});
    if(h.tof && contains(h.models, Zoo::TOF_NEURAL_FUSION_672X804)) all.push_back(Alg::TOF_STEREO_FUSION);
    return all;
}

// The best row of the table that serves the request. An inferred FPS has a margin of 10 %, because a user did not ask for it
std::optional<Pick> best(const Board& board, const std::vector<Alg>& algorithms, Size size, float fps, bool pinned, bool anyModelSize, float cameraFps) {
    const auto usable = [&](const Row& row, bool anySize) {
        const auto* model = std::get_if<Zoo>(&row.config);
        if(!contains(algorithms, row.algorithm) || (model && !contains(board.models, *model))) return false;
        if(row.algorithm == Alg::NEURAL_ASSISTED_STEREO) return fps <= 60 && !(pinned && cameraFps > fps) && nasFits(size);
        return (anySize && model) || fits(row, size);
    };
    for(bool anySize : {false, anyModelSize})
        for(const auto& row : depthTable)
            if(usable(row, anySize) && fpsOf(row, board) >= (pinned ? fps : fps * 0.9f)) return Pick{row.algorithm, row.config};
    if(pinned) return {};
    const Row* fastest = nullptr;
    for(const auto& row : depthTable)
        if(usable(row, false) && (!fastest || fpsOf(row, board) > fpsOf(*fastest, board))) fastest = &row;
    if(fastest) return Pick{fastest->algorithm, fastest->config};
    return contains(algorithms, Alg::STEREO) ? Pick{Alg::STEREO, Preset::FAST_ACCURACY} : Pick{Alg::NEURAL, Zoo::NEURAL_DEPTH_768X480};
}

std::optional<Wired> expected(const Board& board, const Request& q, const std::vector<Alg>& supported) {
    const bool rvc4 = board.rvc4();
    auto algorithm = q.algorithm;
    if(algorithm == Alg::AUTO && contains(supported, Alg::TOF) && (!rvc4 || !contains(supported, Alg::STEREO))) algorithm = Alg::TOF;
    if(algorithm != Alg::AUTO && !contains(supported, algorithm)) return {};
    if(algorithm == Alg::TOF) return Wired{{Alg::TOF, std::monostate{}}, {}, {}};
    if(board.pairs.empty()) return {};
    const auto pair = q.pair.value_or(board.pairs[0]);
    if(pair.left == Socket::CAM_C) return {};

    const std::array users = {q.left, q.right};
    const std::array sockets = {pair.left, pair.right};
    const bool both = q.left.exists && q.right.exists;
    float inferredFps = both ? 0 : 30, cameraFps = 0;
    std::array<Size, 2> modes, complete, defaults, requested{};
    for(int i = 0; i < 2; ++i) {
        const auto size = [&](int mode) { return Size{modesOf(board, sockets[i])[mode].width, modesOf(board, sockets[i])[mode].height}; };
        complete[i] = size(0), defaults[i] = size(1);
        modes[i] = users[i].smallMode ? size(2) : defaults[i];
        float fps = 0;
        for(const auto& [outputSize, outputFps] : users[i].outputs) {
            requested[i] = {std::max(requested[i].first, outputSize.first), std::max(requested[i].second, outputSize.second)};
            fps = std::max(fps, outputFps.value_or(0));
        }
        if(users[i].outputs.empty()) requested[i] = users[i].smallMode ? size(2) : complete[i];
        if(both) inferredFps = std::max(inferredFps, fps > 0 ? fps : 30);
        cameraFps = std::max(cameraFps, users[i].fps.value_or(fps));
        if(rvc4 && q.fps && users[i].fps && *users[i].fps < *q.fps) return {};
    }
    const bool pinned = q.fps.has_value(), fromOutputs = both && requested[0] == requested[1];
    const float fps = q.fps.value_or(inferredFps);
    const Size size = q.size           ? *q.size
                      : pinned && rvc4 ? smaller(modes[0], modes[1])
                      : fromOutputs    ? requested[0]
                      : rvc4           ? smaller(defaults[0], defaults[1])
                                       : smaller(complete[0], complete[1]);
    const auto preset = [&](bool margin) { return (margin ? fps * 0.9f : fps) <= 16 && fits(depthTable[11], size) ? Preset::DEFAULT : Preset::FAST_ACCURACY; };
    if(!rvc4) {
        if((!q.config || q.size) && size.first % 16 != 0) return {};
        const Pick pick{Alg::STEREO, q.config.value_or(preset(true))};
        if(q.size || fromOutputs) return Wired{pick, {size, size}, q.fps};
        return Wired{pick, defaults, q.fps};
    }

    Pick pick{algorithm, q.config.value_or(std::monostate{})};
    if(!q.config && algorithm == Alg::STEREO) pick.second = preset(!pinned);
    if(!q.config && (algorithm == Alg::AUTO || algorithm == Alg::NEURAL)) {
        const bool isAuto = algorithm == Alg::AUTO;
        const auto row = best(board, isAuto ? supported : std::vector{Alg::NEURAL}, size, fps, pinned, pinned && !(isAuto && q.size), isAuto ? cameraFps : 0);
        if(!row) return {};
        pick = *row;
        if(!isAuto && !pinned && fpsOf(rowOf(pick), board) < fps * 0.9f) pick.second = Zoo::NEURAL_DEPTH_768X480;
    }

    const auto wired = [&](Size s, std::optional<float> f) { return Wired{pick, {s, s}, f}; };
    const float limit = limitOf(pick.first, size);
    switch(pick.first) {
        case Alg::STEREO:
            if(size.first % 16 != 0 || (algorithm == Alg::STEREO && !q.config && limit == 0)) return {};
            return wired(size, q.fps);
        case Alg::GPU_STEREO:
            if(algorithm == Alg::GPU_STEREO && limit == 0 && (!q.config || pinned)) return {};
            if(pinned && limit < fps) return {};
            return wired(size, q.fps);
        case Alg::NEURAL: {
            const auto& row = rowOf(pick);
            if(pinned && fpsOf(row, board) < fps) return {};
            const auto [w, h] = smaller(modes[0], modes[1]);
            const bool sameShape = w >= row.width && static_cast<uint64_t>(w) * row.height == static_cast<uint64_t>(h) * row.width;
            return wired(sameShape ? Size{w, h} : Size{row.width, row.height}, q.fps);
        }
        case Alg::NEURAL_ASSISTED_STEREO: {
            const auto* model = std::get_if<Zoo>(&pick.second);
            const float most = model ? nasFps.at(*model) : 60;
            if((pinned && fps > most) || cameraFps > q.fps.value_or(most) || !nasFits(size, pick.second)) return {};
            return wired(nasCameraSize(size, pick.second), pinned || fps <= most ? q.fps : most);
        }
        case Alg::TOF_STEREO_FUSION: {
            float slowest = fps;
            for(const auto& user : users) slowest = std::min(slowest, user.fps.value_or(slowest));
            return wired({576, 360}, slowest);
        }
        case Alg::AUTO:
        case Alg::TOF:
            break;
    }
    return {};
}

struct Program {
    dai::Pipeline pipeline{false};
    std::shared_ptr<Depth> depth;
    std::map<Socket, std::shared_ptr<Camera>> cameras;
    Program(const Board& board, const Request& q, int order = 0, const Board* second = nullptr) {
        const bool depthFirst = order & 1, rightFirst = order & 2, colourPreview = order & 4;
        const auto& device = board.device;
        if(second)
            for(auto socket : {Socket::CAM_A, Socket::CAM_B, Socket::CAM_C})
                pipeline.create<Camera>(second->device)->build(socket)->requestOutput({320, 240}, {}, dai::ImgResizeMode::CROP, 61);
        if(depthFirst) depth = pipeline.create<Depth>(device);
        const auto pair = q.pair ? *q.pair : board.pairs.empty() ? dai::StereoPair{} : board.pairs[0];
        for(bool left : {!rightFirst, rightFirst}) {
            const auto& user = left ? q.left : q.right;
            const auto socket = left ? pair.left : pair.right;
            if(!user.exists) continue;
            const auto& small = modesOf(board, socket)[2];
            const auto camera =
                pipeline.create<Camera>(device)->build(socket, user.smallMode ? std::optional(Size{small.width, small.height}) : std::nullopt, user.fps);
            for(const auto& [size, fps] : user.outputs) camera->requestOutput(size, std::nullopt, dai::ImgResizeMode::CROP, fps);
            cameras[socket] = camera;
        }
        if(colourPreview) pipeline.create<Camera>(device)->build(pair.left == Socket::CAM_A ? Socket::CAM_B : Socket::CAM_A)->requestOutput({1920, 1080});
        if(!depth) depth = pipeline.create<Depth>(device);
        ask(q);
    }
    void ask(const Request& q) {
        q.config ? depth->build(q.algorithm, *q.config, q.fps, q.size) : depth->build(q.algorithm, q.fps, q.size);
        depth->setStereoPair(q.pair);
    }
    std::vector<size_t> state() {
        std::vector<size_t> all = {pipeline.getAllNodes().size(), depth->getNodeMap().size()};
        for(const auto& [socket, camera] : cameras) all.push_back(camera->properties.outputRequests.size());
        return all;
    }
    std::string refusal() {
        try {
            depth->depth();
        } catch(const std::exception& e) {
            return e.what();
        }
        return "";
    }
};

struct Backend {
    Alg algorithm;
    dai::Node::Output *depth, *confidence, *rectifiedLeft = nullptr, *rectifiedRight = nullptr;
    dai::Node::Input *left = nullptr, *right = nullptr;
};
Backend backendOf(const std::shared_ptr<dai::Node>& node) {
    using namespace dai::node;
    if(auto n = std::dynamic_pointer_cast<StereoDepth>(node))
        return {Alg::STEREO, &n->depth, &n->confidenceMap, &n->rectifiedLeft, &n->rectifiedRight, &n->left, &n->right};
    if(auto n = std::dynamic_pointer_cast<NeuralDepth>(node))
        return {Alg::NEURAL, &n->depth, &n->confidence, &n->rectification->output1, &n->rectification->output2, &n->left, &n->right};
    if(auto n = std::dynamic_pointer_cast<GPUStereo>(node))
        return {Alg::GPU_STEREO, &n->depth, &n->confidenceMap, &(*n->rectification)->output1, &(*n->rectification)->output2, &n->left, &n->right};
    if(auto n = std::dynamic_pointer_cast<NeuralAssistedStereo>(node)) {
        auto& rectification = *n->rectification;
        return {Alg::NEURAL_ASSISTED_STEREO, &n->depth, &n->stereoDepth->confidenceMap, &rectification.output1, &rectification.output2, &n->left, &n->right};
    }
    if(auto n = std::dynamic_pointer_cast<dai::beta::node::ToFStereoFusion>(node)) {
        auto& neural = *n->neuralDepth;
        return {Alg::TOF_STEREO_FUSION, &n->depth, &n->confidence, &neural.rectification->output1, &neural.rectification->output2, &neural.left, &neural.right};
    }
    auto n = std::dynamic_pointer_cast<ToF>(node);
    REQUIRE(n != nullptr);
    return {Alg::TOF, &n->depth, &n->confidence};
}

void checkWiring(const Board& board, Program& program, const Wired& want, const std::vector<size_t>& before) {
    auto& depth = *program.depth;
    REQUIRE(depth.getNodeMap().size() == 1);
    const auto backend = backendOf(depth.getNodeMap()[0]);
    CHECK(backend.algorithm == want.pick.first);
    CHECK(Pick{depth.getResolvedAlgorithm(), depth.getResolvedConfig()} == want.pick);
    CHECK(&depth.depth() == backend.depth);
    CHECK(&depth.confidence() == backend.confidence);
    CHECK(depth.hasRectifiedOutputs() == (want.pick.first != Alg::TOF));
    if(want.pick.first == Alg::TOF) {
        CHECK_FALSE(depth.getResolvedStereoPair());
        CHECK_THROWS_WITH(depth.rectifiedLeft(), ContainsSubstring("TOF"));
        CHECK_THROWS_WITH(depth.rectifiedRight(), ContainsSubstring("TOF"));
        const auto after = program.state();
        CHECK(std::equal(after.begin() + 2, after.end(), before.begin() + 2));
        return;
    }
    CHECK(&depth.rectifiedLeft() == backend.rectifiedLeft);
    CHECK(&depth.rectifiedRight() == backend.rectifiedRight);
    const auto pair = depth.getResolvedStereoPair().value(), asked = depth.getRequestedStereoPair().value_or(board.pairs[0]);
    CHECK((pair.left == asked.left && pair.right == asked.right));
    CHECK(pair.isVertical == (pair.left == Socket::CAM_A));
    CHECK_THAT(pair.baseline, WithinAbs(pair.left == Socket::CAM_A ? 3.75 : 7.5, 1e-4));
    std::map<Socket, std::vector<std::shared_ptr<Camera>>> cameras;
    for(const auto& node : program.pipeline.getAllNodes())
        if(const auto camera = std::dynamic_pointer_cast<Camera>(node); camera && camera->getDevice() == board.device)
            cameras[camera->getBoardSocket()].push_back(camera);
    for(const bool left : {true, false}) {
        const auto& same = cameras[left ? pair.left : pair.right];
        REQUIRE(same.size() == 1);
        const auto& requests = same[0]->properties.outputRequests;
        const auto old = program.cameras.find(left ? pair.left : pair.right);
        if(old != program.cameras.end()) CHECK(old->second == same[0]);
        CHECK(requests.size() == (old == program.cameras.end() ? 1 : before[2 + (old != program.cameras.begin())] + 1));
        CHECK(std::get<Size>(*requests.back().size.value) == want.sizes[left ? 0 : 1]);
        const auto& fps = requests.back().fps.value;
        CHECK((fps ? std::optional(std::get<float>(*fps)) : std::nullopt) == want.fps);
        const auto links = same[0]->getOutputRef("dynamicOutputs", std::to_string(requests.size() - 1))->getConnections();
        REQUIRE(links.size() == 1);
        CHECK(links[0].in == (left ? backend.left : backend.right));
    }
}

Size randomSize(Rand& r) {
    const std::vector<Size> common = {{640, 400}, {640, 480}, {960, 600}, {1280, 800}, {1920, 1440}, {1280, 1280}, {2592, 1944}, {648, 400}};
    while(true) {
        Size size = common[r.integer(0, static_cast<int>(common.size()) - 1)];
        if(r.integer(0, 1)) {
            const auto side = [&](uint32_t limit) {
                const double scale = std::array{M_SQRT1_2, 1., M_SQRT2}[r.integer(0, 2)];
                return static_cast<uint32_t>(limit * scale) + r.integer(-1, 2);
            };
            size = {side(depthTable[r.integer(0, 15)].width), side(depthTable[r.integer(0, 15)].height)};
            if(r.integer(0, 1)) size.first &= ~15u;
        }
        if(limitOf(Alg::NEURAL_ASSISTED_STEREO, size) == 0 || nasFits(size)) return size;  // Left out: sizes that AUTO gives to NAS, and NAS refuses them
    }
}
Request randomRequest(const Board& board, Rand& r, const std::vector<Alg>& supported) {
    const auto fps = [&] {
        const float limit = std::array{5.f, 8.f, 16.f, 20.f, 30.f, 38.f, 45.f, 55.f, 60.f}[r.integer(0, 8)];
        return std::array{limit, limit, limit + 0.2f, limit / 0.9f - 0.1f, limit / 0.9f + 0.1f}[r.integer(0, 4)];
    };
    Request q;
    if(r.integer(0, 2) == 0) q.algorithm = r.integer(0, 9) ? supported[r.integer(0, static_cast<int>(supported.size()) - 1)] : Alg(r.integer(1, 6));
    if(r.integer(0, 1)) q.fps = fps();
    if(r.integer(0, 1)) q.size = randomSize(r);
    if(q.algorithm != Alg::AUTO && !r.integer(0, 2)) {
        q.config = std::monostate{};
        if(q.algorithm == Alg::STEREO) q.config = Preset(r.integer(0, 7));
        if((q.algorithm == Alg::NEURAL || q.algorithm == Alg::NEURAL_ASSISTED_STEREO) && !board.models.empty()) {
            do q.config = board.models[r.integer(0, static_cast<int>(board.models.size()) - 1)];
            while(*q.config == Depth::Config(Zoo::TOF_NEURAL_FUSION_672X804));
        }
    }
    if(board.pairs.empty()) return q;
    if(r.integer(0, 1)) q.pair = dai::StereoPair{r.integer(0, 1) ? Socket::CAM_A : Socket::CAM_B, Socket::CAM_C};
    if(!r.integer(0, 19)) q.pair = dai::StereoPair{Socket::CAM_C, Socket::CAM_B};
    const auto outputSize = [&] {
        auto size = randomSize(r);
        if(!board.rvc4()) size.first &= ~15u;  // Left out: Depth refuses other widths only after it added nodes
        return size;
    };
    const auto common = std::pair{outputSize(), std::optional(fps())};
    for(auto* user : {&q.left, &q.right}) {
        if(!r.integer(0, 3)) continue;
        user->exists = true;
        if(!r.integer(0, 2)) user->fps = r.integer(0, 1) && q.fps ? *q.fps : std::array{60.f, 20.f}[r.integer(0, 1)];
        user->smallMode = !r.integer(0, 3);
        if(r.integer(0, 1)) user->outputs.push_back(common);
        if(!r.integer(0, 3)) user->outputs.push_back({outputSize(), r.integer(0, 1) ? std::optional(fps()) : std::nullopt});
    }
    return q;
}
Request servableRequest(const Board& board, Rand& r, Alg algorithm, bool withConfig) {
    auto q = randomRequest(board, r, {algorithm});
    q.algorithm = algorithm, q.fps = 5.f, q.size = {640, 400};
    q.config.reset();
    if(withConfig) q.config = std::monostate{};
    if(withConfig && algorithm == Alg::STEREO) q.config = Preset(r.integer(0, 7));
    if(withConfig && (algorithm == Alg::NEURAL || algorithm == Alg::NEURAL_ASSISTED_STEREO)) q.config = depthTable[r.integer(0, 9)].config;
    if(q.pair && (q.pair->left == Socket::CAM_C || algorithm == Alg::TOF_STEREO_FUSION)) q.pair.reset();
    for(auto* user : {&q.left, &q.right}) {
        if(user->fps) user->fps = q.fps;
        for(auto& output : user->outputs) output.second = q.fps;
        if(algorithm == Alg::TOF_STEREO_FUSION) user->smallMode = false;
    }
    return q;
}

}  // namespace

TEST_CASE("a device has the depth algorithms that its cameras, its models and its hardware allow, and the default one is what AUTO wires") {
    auto neuralOnly = firstModels;
    neuralOnly.pop_back();
    for(auto platform : {Platform::RVC2, Platform::RVC4}) {
        Board board(platform);
        for(int bits = 0; bits < 8; ++bits)
            for(const auto& models : {allModels, firstModels, neuralOnly, {Zoo::NEURAL_DEPTH_576X360, Zoo::NEURAL_DEPTH_384X240}, {}}) {
                if(models != allModels && !(board.rvc4() && (bits & 2))) continue;
                const Hardware h{StereoSensor(bits % 3), (bits & 1) != 0, (bits & 2) != 0, (bits & 4) != 0, models};
                board.set(h);
                CAPTURE(int(platform), bits, models.size());
                CHECK(board.device->getStereoPairs().size() == board.pairs.size());
                const auto got = Depth::getSupportedAlgorithms(board.device), want = supportedBy(board, h);
                CHECK(std::set<Alg>(got.begin(), got.end()) == std::set<Alg>(want.begin(), want.end()));
                CHECK(got.size() == want.size());
                Program program(board, {});
                if(want.empty()) {
                    CHECK_THROWS_WITH(Depth::getDefaultAlgorithm(board.device), ContainsSubstring("no stereo camera pair"));
                    CHECK_THAT(program.refusal(), ContainsSubstring("no stereo camera pair"));
                    continue;
                }
                CHECK(program.refusal() == "");
                const auto chosen = program.depth->getResolvedAlgorithm();
                CHECK(contains(want, chosen));
                CHECK((chosen == Alg::TOF) == (h.tof && !(board.rvc4() && h.calibrated)));
                CHECK(chosen != Alg::TOF_STEREO_FUSION);
                CHECK(Depth::getDefaultAlgorithm(board.device) == chosen);
            }
    }
}

TEST_CASE("Depth wires the best algorithm that serves the request with one camera for each socket, or refuses the request and changes nothing") {
    std::map<int, int> seen;
    Board boards[] = {Board(Platform::RVC4), Board(Platform::RVC2), Board(Platform::RVC4, {}, "1.45.0")};
    const unsigned first = seeds(1) * 60;
    for(unsigned n = first; n < first + 60; ++n) {
        Rand r(n);
        const int turn = static_cast<int>(n - first);
        const bool forced = turn < 13, rvc2 = !forced && !r.integer(0, 3), oldOs = !forced && !rvc2 && r.integer(0, 1);
        auto &board = boards[rvc2 ? 1 : oldOs ? 2 : 0], &other = boards[rvc2 ? 0 : 1];
        Hardware h;
        h.stereo = StereoSensor(std::max(0, r.integer(-1, 2)));
        h.tof = r.integer(0, 1), h.gpu = r.integer(0, 3), h.calibrated = !h.tof || r.integer(0, 9);
        if(const int models = r.integer(0, 5); models < 4) h.models = models ? firstModels : std::vector<Zoo>{};
        if(forced) h = {SMALL, true};
        board.set(h);
        const auto supported = supportedBy(board, h);
        auto q = turn < 12 ? servableRequest(board, r, Alg(1 + turn % 6), turn >= 6) : randomRequest(board, r, supported);
        if(turn == 12) q = {Alg::AUTO, {}, 1000.f};
        const auto want = expected(board, q, supported);
        const bool fusion = want && want->pick.first == Alg::TOF_STEREO_FUSION;
        // Left out: Depth refuses cameras of different sizes for the fusion only after it added nodes
        if(fusion && (q.left.smallMode != q.right.smallMode || (q.pair && q.pair->left == Socket::CAM_A))) continue;
        CAPTURE(n, rvc2, oldOs, int(q.algorithm), q.config.has_value(), q.fps, q.size, supported.size(), board.models.size());
        const int order = r.integer(0, 7);
        const bool second = !r.integer(0, 3) && !fusion;  // Left out: the fusion takes the ToF sensor of the wrong device
        Program program(board, q, order, second ? &other : nullptr);
        const auto before = program.state();
        const auto text = program.refusal();
        CAPTURE(text, want.has_value());
        REQUIRE(text.empty() == want.has_value());
        if(forced) REQUIRE(want.has_value() == (turn < 12));
        seen[want ? static_cast<int>(want->pick.first) : -1]++;
        if(want) {
            checkWiring(board, program, *want, before);
            continue;
        }
        CHECK(program.state() == before);
        program.ask({board.pairs.empty() ? Alg::TOF : Alg::STEREO, {}, {}, Size{640, 400}});
        CHECK(program.refusal() == "");
        CHECK(program.depth->getNodeMap().size() == 1);
    }
    for(int result : {-1, 1, 2, 3, 4, 5, 6}) {
        CAPTURE(result);
        CHECK(seen[result] > 0);
    }
}

TEST_CASE("the size limits and the FPS limits of the depth table are exact") {
    const auto wires = [](const Board& board, const Request& q) {
        Program program(board, q);
        return program.refusal().empty() && program.depth->getResolvedAlgorithm() == q.algorithm;
    };
    Board board;
    for(const auto& row : depthTable) {
        CAPTURE(int(row.algorithm), row.width, row.height, row.fps);
        const auto config = std::holds_alternative<std::monostate>(row.config) ? std::nullopt : std::optional(row.config);
        if(row.algorithm == Alg::STEREO) continue;  // It takes a higher FPS with a warning
        CHECK(wires(board, {row.algorithm, config, row.fps, Size{row.width, row.height}}));
        CHECK_FALSE(wires(board, {row.algorithm, config, row.fps + 0.05f, Size{row.width, row.height}}));
    }
    const auto checkNas = [&](std::optional<Depth::Config> config, float fps, Size asked, Size wired) {
        CAPTURE(fps, asked.first, asked.second);
        Request q{Alg::NEURAL_ASSISTED_STEREO, config, fps, asked};
        q.left.exists = q.right.exists = true;
        Program program(board, q);
        CHECK(program.refusal() == "");
        const auto& camera = program.cameras.at(Socket::CAM_C);
        CHECK(camera->getMaxRequestedWidth() == wired.first);
        CHECK(camera->getMaxRequestedHeight() == wired.second);
    };
    for(const auto& [model, fps] : nasFps) {
        checkNas(model, fps, {640, 400}, nasCameraSize({640, 400}, model));
        CHECK_FALSE(wires(board, {Alg::NEURAL_ASSISTED_STEREO, model, fps + 0.05f, Size{640, 400}}));
    }
    checkNas(Zoo::NEURAL_DEPTH_1056X660, 5, {640, 400}, {1152, 720});
    for(auto [asked, wired] :
        {std::pair{Size{640, 400}, Size{640, 400}}, {{640, 401}, {640, 404}}, {{767, 480}, {768, 484}}, {{1000, 563}, {1024, 580}}, {{200, 100}, {384, 240}}})
        checkNas({}, 30, asked, wired);
    for(auto [algorithm, w, h] : {std::tuple{Alg::STEREO, 1280u, 1280u}, {Alg::GPU_STEREO, 2592u, 1944u}, {Alg::NEURAL_ASSISTED_STEREO, 1280u, 800u}}) {
        CHECK(wires(board, {algorithm, {}, 5.f, Size{w, h}}));
        CHECK_FALSE(wires(board, {algorithm, {}, 5.f, Size{w + 16, h}}));
        CHECK_FALSE(wires(board, {algorithm, {}, 5.f, Size{w, h + 1}}));
    }
    for(const auto& row : depthTable) {
        if(row.algorithm != Alg::NEURAL) continue;
        board.set({SMALL, false, true, true, {std::get<Zoo>(row.config)}});
        board.camera.on("isNeuralDepthSupported", true);
        for(double scale : {M_SQRT1_2, M_SQRT2})
            for(auto [dw, dh] : {std::pair{0, 0}, {1, 0}, {0, 1}}) {
                const int out = scale > 1 ? 1 : -1;
                const Size size{static_cast<uint32_t>(row.width * scale) + dw * out, static_cast<uint32_t>(row.height * scale) + dh * out};
                Request q;
                q.left = q.right = {true, {}, false, {{size, 5.f}}};
                Program program(board, q);
                const auto text = program.refusal();
                CAPTURE(size, text);
                if(dw + dh == 0) CHECK(text == "");
                CHECK((Pick{program.depth->getResolvedAlgorithm(), program.depth->getResolvedConfig()} == Pick{Alg::NEURAL, row.config}) == (dw + dh == 0));
            }
    }
}

TEST_CASE("the outputs of the user choose the size of the depth, but on RVC4 the sensor mode chooses it next to a requested FPS") {
    Board rvc2(Platform::RVC2, {MEDIUM}), rvc4;
    const auto withOutputs = [](Size size, std::optional<float> fps) {
        Request q{Alg::STEREO, {}, fps};
        q.left = q.right = {true, {}, false, {{size, 10.f}}};
        return q;
    };
    for(auto [sensor, size] : {std::pair{MEDIUM, "2592x1944"}, {LARGE, "4000x3000"}}) {
        rvc4.set({sensor});
        CHECK_THAT(Program(rvc4, withOutputs({640, 400}, 10.f)).refusal(), ContainsSubstring(size + std::string(" is not supported by STEREO")));
        for(auto* board : {&rvc2, &rvc4}) {
            Program program(*board, withOutputs({640, 400}, board->rvc4() ? std::nullopt : std::optional(10.f)));
            CHECK(program.refusal() == "");
            CHECK((program.depth->getResolvedConfig() == Depth::Config(Preset::DEFAULT)));
            CHECK(program.cameras.at(Socket::CAM_B)->getMaxRequestedWidth() == 640);
        }
    }
    rvc4.set({});
    for(bool left : {true, false}) {
        Request q{Alg::GPU_STEREO, {}, 40.f};
        q.left.exists = q.right.exists = true, (left ? q.left : q.right).smallMode = true;
        Program program(rvc4, q);
        CHECK(program.refusal() == "");
        for(const auto& [socket, camera] : program.cameras) CHECK(std::get<Size>(*camera->properties.outputRequests.back().size.value) == Size{640, 400});
    }
    auto preview = withOutputs({1288, 800}, 10.f);
    preview.size = {640, 400};
    CHECK(Program(rvc4, preview).refusal() == "");
    Program alone(rvc4, {});
    CHECK(alone.refusal() == "");
    CHECK((alone.depth->getResolvedConfig() == Depth::Config(Zoo::NEURAL_DEPTH_1056X660)));
    rvc4.setFeatures({FakeCamera::sensor(Socket::CAM_B, Sensor::MONO, {{5008, 4000}}), FakeCamera::sensor(Socket::CAM_C, Sensor::MONO, {{5000, 4004}})});
    CHECK_THAT(Program(rvc4, {Alg::STEREO, {}, 10.f}).refusal(), ContainsSubstring("no valid full resolution"));
}

TEST_CASE("the selection gives the answers that a person reads from the depth table, and the same again when the program asks for the answer") {
    struct Example {
        Hardware hardware;
        std::optional<float> fps;
        Size outputs;
        float outputFps;
        Pick want;
        std::optional<Size> size = {};
        Alg asked = Alg::AUTO;
    };
    const Hardware all, old{SMALL, false, true, true, firstModels}, medium{MEDIUM}, stereo{SMALL, false, true, false, {}},
        withGpu{SMALL, false, true, true, {}},
        without768{SMALL, false, true, true, {Zoo::NEURAL_DEPTH_576X360, Zoo::NEURAL_DEPTH_480X300, Zoo::NEURAL_DEPTH_384X240, Zoo::NEURAL_DEPTH_288X180}};
    const Pick nas{Alg::NEURAL_ASSISTED_STEREO, std::monostate{}}, gpu{Alg::GPU_STEREO, std::monostate{}}, best{Alg::STEREO, Preset::DEFAULT},
        fast{Alg::STEREO, Preset::FAST_ACCURACY};
    const auto neural = [](Zoo model) { return Pick{Alg::NEURAL, model}; };
    const std::vector<Example> examples = {
        {all, {}, {640, 400}, 30, neural(Zoo::NEURAL_DEPTH_864X540)},
        {old, {}, {640, 400}, 30, neural(Zoo::NEURAL_DEPTH_768X480)},
        {all, {}, {1280, 800}, 5, neural(Zoo::NEURAL_DEPTH_1248X780)},
        {all, {}, {1248, 780}, 21, neural(Zoo::NEURAL_DEPTH_1248X780)},
        {all, 21.f, {1248, 780}, 21, neural(Zoo::NEURAL_DEPTH_1056X660), Size{1248, 780}},
        {all, 60.f, {640, 400}, 60, nas, Size{1280, 800}},
        {old, 60.f, {640, 400}, 60, nas},
        {old, 50.f, {640, 400}, 60, neural(Zoo::NEURAL_DEPTH_768X480)},  // NAS cannot drop frames of the cameras
        {all, {}, {1280, 800}, 61, neural(Zoo::NEURAL_DEPTH_960X600)},
        {all, 60.f, {640, 400}, 60, neural(Zoo::NEURAL_DEPTH_768X480), Size{1280, 800}, Alg::NEURAL},
        {medium, 30.f, {640, 400}, 30, neural(Zoo::NEURAL_DEPTH_1056X660)},
        {all, 30.f, {640, 400}, 30, fast, Size{1280, 1000}},
        {all, {}, {1920, 1440}, 30, gpu},
        {stereo, {}, {1920, 1440}, 30, fast},
        {stereo, 16.f, {640, 400}, 16, best, Size{640, 400}},
        {stereo, 16.1f, {640, 400}, 17, fast, Size{640, 400}},
        {withGpu, 30.f, {640, 400}, 30, fast, Size{640, 400}},
        {stereo, {}, {640, 400}, 100, fast},
        {all, {}, {640, 400}, 100, neural(Zoo::NEURAL_DEPTH_768X480)},
        {without768, {}, {640, 400}, 100, neural(Zoo::NEURAL_DEPTH_576X360)},
        {withGpu, 50.f, {640, 400}, 60, gpu, Size{640, 400}},
        {withGpu, 5.f, {640, 400}, 5, gpu, Size{2592, 1944}},
        {withGpu, 5.f, {640, 400}, 5, gpu, Size{648, 400}},  // StereoDepth needs a multiple of 16
    };
    Board board;
    for(size_t i = 0; i < examples.size(); ++i) {
        const auto& example = examples[i];
        board.set(example.hardware);
        Request q{example.asked, {}, example.fps, example.size};
        q.left = q.right = {true, {}, false, {{example.outputs, example.outputFps}}};
        for(bool again : {false, true}) {
            CAPTURE(i, again);
            Program program(board, q);
            CHECK(program.refusal() == "");
            CHECK(int(program.depth->getResolvedAlgorithm()) == int(example.want.first));
            CHECK((program.depth->getResolvedConfig() == example.want.second));
            q.algorithm = example.want.first, q.config = example.want.second;
        }
    }
}

TEST_CASE("NeuralDepth uses the older FPS limits below OS 1.47 or when the OS version is unknown, without a warning") {
    std::mutex mutex;
    std::vector<std::string> warnings;
    struct LogGuard {
        int id;
        ~LogGuard() {
            dai::removeLogCallback(id);
        }
    };
    const LogGuard logGuard{dai::addLogCallback([&](const dai::LogMessage& message) {
        if(message.level == dai::LogLevel::WARN && message.payload.find("Depth:") != std::string::npos) {
            const std::lock_guard<std::mutex> lock(mutex);
            warnings.push_back(message.payload);
        }
    })};
    const std::vector<std::optional<std::string>> versions = {std::nullopt, "", "1.35.0", "1.46.9", "1.47.0"};
    const std::vector<Request> requests = {{Alg::NEURAL, {}, 30.f, Size{640, 400}},
                                           {Alg::NEURAL, {}, 30.f},
                                           {Alg::NEURAL, {}, 60.f, Size{1280, 800}},
                                           {Alg::NEURAL, {}, 20.f, Size{1248, 780}},
                                           {Alg::AUTO, {}, {}, Size{1280, 800}},
                                           {Alg::AUTO, {}, 30.f, Size{640, 400}}};
    for(const auto& osVersion : versions) {
        CAPTURE(osVersion.value_or("<error>"));
        Board board(Platform::RVC4, {}, osVersion);
        const auto supported = supportedBy(board, {});
        for(const auto& row : depthTable) {
            if(row.algorithm != Alg::NEURAL) continue;
            const float fps = fpsOf(row, board);
            CAPTURE(row.width, row.height, fps);
            Program program(board, {Alg::NEURAL, row.config, fps});
            program.depth->ThreadedNode::setLogLevel(dai::LogLevel::WARN);
            CHECK(program.refusal() == "");
            CHECK_FALSE(Program(board, {Alg::NEURAL, row.config, fps + 0.05f}).refusal().empty());
        }
        CHECK_THAT(Program(board, {Alg::NEURAL, Zoo::NEURAL_DEPTH_1248X780, 30.f}).refusal(),
                   ContainsSubstring("NEURAL_DEPTH_1248X780") && ContainsSubstring("30 FPS") && ContainsSubstring(board.fastNeural ? "20 FPS" : "8.5 FPS"));
        for(const auto& q : requests) {
            Program program(board, q);
            REQUIRE(program.refusal() == "");
            CHECK(Pick{program.depth->getResolvedAlgorithm(), program.depth->getResolvedConfig()} == expected(board, q, supported)->pick);
        }
        CHECK(Depth::getDefaultAlgorithm(board.device) == (board.fastNeural ? Alg::NEURAL : Alg::NEURAL_ASSISTED_STEREO));
    }
    const std::lock_guard<std::mutex> lock(mutex);
    CHECK(warnings.empty());
}

TEST_CASE("a stereo preset of the user stays also above the verified limits, with a warning") {
    Board board;
    std::mutex mutex;
    std::vector<std::string> warnings;
    const int callback = dai::addLogCallback([&](const dai::LogMessage& message) {
        const std::lock_guard<std::mutex> lock(mutex);
        if(message.payload.find("verified") != std::string::npos) warnings.push_back(message.payload);
    });
    for(auto [preset, fps, size] : {std::tuple{Preset::DEFAULT, 30.f, Size{640, 400}},
                                    {Preset::FACE, 30.f, {640, 400}},
                                    {Preset::FACE, 60.f, {640, 400}},
                                    {Preset::DEFAULT, 5.f, {1920, 1440}}}) {
        Program program(board, {Alg::STEREO, preset, fps, size});
        program.depth->ThreadedNode::setLogLevel(dai::LogLevel::WARN);
        CHECK(program.refusal() == "");
        CHECK((program.depth->getResolvedConfig() == Depth::Config(preset)));
    }
    const auto count = [&] {
        const std::lock_guard<std::mutex> lock(mutex);
        return warnings.size();
    };
    CHECK(soon([&] { return count() >= 2; }));
    dai::removeLogCallback(callback);
    REQUIRE(warnings.size() == 2);
    CHECK_THAT(warnings[0], ContainsSubstring("only up to 30 FPS at 640x400"));
    CHECK_THAT(warnings[1], ContainsSubstring("1920x1440"));
}

TEST_CASE("an aligned depth comes from StereoDepth on RVC2, else from an ImageAlign, which runs on the host only for RVC2") {
    for(auto platform : {Platform::RVC2, Platform::RVC4}) {
        Board board(platform, {SMALL, true});
        for(auto algorithm : Depth::getSupportedAlgorithms(board.device)) {
            CAPTURE(int(platform), int(algorithm));
            dai::Pipeline p(false);
            auto* target = p.create<Camera>(board.device)->build(Socket::CAM_A)->requestOutput({640, 400});
            const auto depth = p.create<Depth>(board.device)->build(algorithm)->setAlignTo(*target);
            auto* out = &depth->depth();
            const auto nodes = depth->getNodeMap();
            const auto backend = backendOf(nodes[0]);
            REQUIRE(target->getConnections().size() == 1);
            const auto* aligned = target->getConnections()[0].in;
            if(platform == Platform::RVC2 && algorithm == Alg::STEREO) {
                CHECK(aligned == &std::dynamic_pointer_cast<dai::node::StereoDepth>(nodes[0])->inputAlignTo);
                CHECK(out == backend.depth);
                continue;
            }
            REQUIRE(nodes.size() == 2);
            const auto align = std::dynamic_pointer_cast<dai::node::ImageAlign>(nodes[1]);
            REQUIRE(align != nullptr);
            CHECK(aligned == &align->inputAlignTo);
            REQUIRE(backend.depth->getConnections().size() == 1);
            CHECK(backend.depth->getConnections()[0].in == &align->input);
            CHECK(out == &align->outputAligned);
            CHECK(align->runOnHost() == (platform == Platform::RVC2));
        }
    }
}

TEST_CASE("the error of a refused request names what is wrong") {
    enum Device { RVC4, OLD_RVC4, ONLY_STEREO, RVC2 };
    struct Refusal {
        Device device;
        Request request;
        std::vector<std::string> words;
    };
    const auto cameras = [](Alg algorithm, std::optional<float> fps, float left, float right, bool outputs = false) {
        Request q{algorithm, {}, fps, Size{640, 400}};
        q.left = {true, outputs ? std::nullopt : std::optional(left)}, q.right = {true, outputs ? std::nullopt : std::optional(right)};
        if(outputs) q.left.outputs = {{{640, 400}, left}}, q.right.outputs = {{{640, 400}, right}};
        return q;
    };
    const auto withModel = [](Request q, Zoo model) { return q.config = model, q; };
    const Depth::Config none = std::monostate{}, preset = Preset::DEFAULT, small = Zoo::NEURAL_DEPTH_NANO, large = Zoo::NEURAL_DEPTH_1248X780;
    constexpr auto STEREO = Alg::STEREO, NEURAL = Alg::NEURAL, NAS = Alg::NEURAL_ASSISTED_STEREO, GPU = Alg::GPU_STEREO, FUSION = Alg::TOF_STEREO_FUSION;
    const auto fastCameras = [&](Size size, float fps, float cameraFps) {
        auto q = cameras(Alg::AUTO, fps, cameraFps, cameraFps);
        return q.size = size, q;
    };
    const std::string hint = "Configure both cameras at 40 FPS";
    std::vector<Refusal> rows = {
        {OLD_RVC4, {Alg::TOF}, {"TOF is not supported"}},
        {OLD_RVC4, {FUSION, none}, {"TOF_STEREO_FUSION is not supported on this device"}},
        {RVC2, {NEURAL}, {"NEURAL is not supported"}},
        {RVC2, {GPU, none}, {"GPU_STEREO is not supported"}},
        {RVC4, {Alg::AUTO, none}, {"AUTO"}},
        {RVC4, {STEREO, small}, {"STEREO", "PresetMode"}},
        {RVC4, {NEURAL, preset}, {"NEURAL", "DeviceModelZoo"}},
        {RVC4, {NAS, preset}, {"NAS", "DeviceModelZoo"}},
        {RVC4, {NAS, Zoo::TOF_NEURAL_FUSION_672X804}, {"NAS", "not a NeuralDepth model"}},
        {RVC4, {GPU, small}, {"GPU_STEREO", "empty"}},
        {RVC4, {Alg::TOF, preset}, {"TOF", "empty"}},
        {RVC4, {FUSION, preset}, {"TOF_STEREO_FUSION", "empty"}},
        {OLD_RVC4, {NEURAL, large}, {"not available on this device"}},
        {OLD_RVC4, {NAS, large}, {"not available on this device"}},
        {RVC4, {STEREO, {}, {}, {}, dai::StereoPair{Socket::CAM_C, Socket::CAM_B}}, {"not reported by Device::getStereoPairs()"}},
        {RVC4, {Alg::AUTO, {}, 1000.f}, {"1000 FPS"}},
        {RVC4, {NEURAL, {}, 1000.f}, {"1000 FPS"}},
        {RVC4, {NEURAL, large, 30.f}, {"NEURAL_DEPTH_1248X780", "30 FPS", "20 FPS"}},
        {RVC4, {GPU, none, 30.f, Size{1920, 1440}}, {"GPU_STEREO cannot serve", "30 FPS at 1920x1440"}},
        {RVC4, {GPU, none, 5.f, Size{3000, 2000}}, {"3000x2000 is not supported by GPU_STEREO", "2592x1944"}},
        {RVC4, {NAS, small, 30.f, Size{1200, 800}}, {"NAS", "1200x800", "maximum supported size is 1280x800"}},
        {RVC4, {NAS, small, 30.f, Size{UINT32_MAX, 800}}, {"NAS", "4294967295x800", "maximum supported size is 1280x800"}},
        {RVC4, {NAS, large, 30.f}, {"NEURAL_DEPTH_1248X780", "at most 8.5 FPS"}},
        {RVC4, withModel(cameras(NAS, {}, 5, 25), Zoo::NEURAL_DEPTH_1248X780), {"at most 8.5 ", "runs at 25 FPS"}},
        {RVC4, withModel(cameras(NAS, 8.f, 25, 8, true), Zoo::NEURAL_DEPTH_1248X780), {"at most 8 ", "runs at 25 FPS"}},
        {RVC4, fastCameras({1280, 800}, 40, 60), {"requested 40 FPS at processing size 1280x800", "configured at 60 FPS", hint}},
        {RVC4, fastCameras({1920, 1200}, 40, 60), {"requested 40 FPS at processing size 1920x1200"}},
        {RVC4, fastCameras({1280, 800}, 61, 120), {"requested 61 FPS"}},
        {RVC4, fastCameras({3000, 2000}, 5, 60), {"no available algorithm supports processing size 3000x2000"}},
        {ONLY_STEREO, fastCameras({1280, 800}, 40, 60), {"requested 40 FPS"}},
        {ONLY_STEREO, {Alg::AUTO, {}, 5.f, Size{648, 400}}, {"supports processing size 648x400"}},
        {RVC2, {STEREO, {}, {}, Size{648, 400}}, {"multiple of 16", "648x400"}},
        {RVC4, {STEREO, {}, 30.f, Size{1288, 1400}}, {"multiple of 16"}},
    };
    for(float fps : {0.f, -5.f, NAN, INFINITY}) rows.push_back({RVC4, {STEREO, {}, fps, Size{640, 400}}, {"positive and finite"}});
    for(auto size : {Size{640, 0}, Size{0, 400}}) rows.push_back({RVC4, {STEREO, preset, {}, size}, {"must be positive"}});
    for(auto algorithm : {Alg::AUTO, STEREO, NEURAL, GPU, FUSION}) {
        rows.push_back({RVC4, cameras(algorithm, 30, 15, 30), {"left FPS (15)", "FPS (30)"}});
        rows.push_back({RVC4, cameras(algorithm, 30, 30, 15), {"right FPS (15)", "FPS (30)"}});
    }
    const Board boards[] = {Board(Platform::RVC4, {SMALL, true}),
                            Board(Platform::RVC4, {SMALL, false, true, true, firstModels}),
                            Board(Platform::RVC4, {SMALL, false, true, false, {}}),
                            Board(Platform::RVC2)};
    for(const auto& [device, request, words] : rows) {
        Program program(boards[device], request);
        const auto before = program.state();
        const auto text = program.refusal();
        for(const auto& word : words) CHECK_THAT(text, ContainsSubstring(word));
        CHECK((text.find("NAS supports this size and FPS") != std::string::npos) == contains(words, hint));
        CHECK(program.state() == before);
        CHECK_FALSE(program.depth->getResolvedStereoPair());
    }
}

TEST_CASE("the first question for an output wires Depth, and later changes are refused") {
    Board board(Platform::RVC2);
    CHECK_THROWS_WITH(Depth::getSupportedAlgorithms(nullptr), ContainsSubstring("requires a device"));
    CHECK_THROWS_WITH(Depth::getDefaultAlgorithm(nullptr), ContainsSubstring("requires a device"));
    CHECK_THROWS_WITH(Depth::create()->hasRectifiedOutputs(), ContainsSubstring("attach the node to a pipeline"));
    {
        const Board rvc4;
        dai::Pipeline p(false);
        const auto simple = p.create<Depth>(rvc4.device);
        simple->depth();
        CHECK(simple->getResolvedAlgorithm() == Depth::getDefaultAlgorithm(rvc4.device));
    }
    dai::Pipeline p(false);
    p.setAutoCalibrationMode(dai::PipelineAutoCalibrationMode::OFF);
    const auto depth = p.create<Depth>(board.device)->build(Alg::GPU_STEREO);
    CHECK_NOTHROW(p.build());
    CHECK(depth->getNodeMap().empty());
    CHECK_THROWS_WITH(depth->confidence(), ContainsSubstring("GPU_STEREO is not supported"));

    depth->build(Alg::STEREO)->setStereoPair(dai::StereoPair{Socket::CAM_A, Socket::CAM_C});
    for(auto [left, right] : {std::pair{Socket::CAM_B, Socket::CAM_B}, {Socket::AUTO, Socket::CAM_C}, {Socket::CAM_B, Socket::AUTO}})
        CHECK_THROWS_WITH(depth->setStereoPair(dai::StereoPair{left, right}), ContainsSubstring("two distinct, explicit camera sockets"));
    CHECK_FALSE(depth->getResolvedStereoPair());
    CHECK(depth->hasRectifiedOutputs());
    CHECK(depth->getResolvedStereoPair()->left == Socket::CAM_A);
    CHECK(depth->getResolvedStereoPair()->isVertical);
    CHECK((depth->getResolvedConfig() == Depth::Config(Preset::FAST_ACCURACY)));
    const std::string locked = "must be called before the graph is wired";
    CHECK_THROWS_WITH(depth->build(30), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->build(Alg::NEURAL, 30), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->build(Alg::NEURAL, Zoo::NEURAL_DEPTH_NANO), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->setAlgorithm(Alg::NEURAL), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->setConfig(Preset::DEFAULT), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->setStereoPair(std::nullopt), ContainsSubstring(locked));
    CHECK_THROWS_WITH(depth->setAlignTo(depth->depth()), ContainsSubstring(locked));
    CHECK(p.getAllNodes().size() == 4);

    board.set({SMALL, true});
    const auto tof = p.create<Depth>(board.device)->build(Alg::STEREO)->setStereoPair(dai::StereoPair{Socket::CAM_C, Socket::CAM_B});
    tof->setAlgorithm(Alg::TOF);
    CHECK_NOTHROW(tof->confidence());
    CHECK(tof->getRequestedStereoPair());
    CHECK_FALSE(tof->getResolvedStereoPair());
    const auto first = p.create<Depth>(board.device)->build(Alg::STEREO)->setConfig(Preset::FACE)->setStereoPair(board.pairs[1])->setStereoPair(std::nullopt);
    CHECK_FALSE(first->getRequestedStereoPair());
    CHECK(first->getRequestedAlgorithm() == Alg::STEREO);
    CHECK((first->getRequestedConfig() == Depth::Config(Preset::FACE)));
    CHECK_NOTHROW(first->rectifiedRight());
    CHECK((first->getResolvedConfig() == Depth::Config(Preset::FACE)));
    CHECK(first->getResolvedStereoPair()->left == Socket::CAM_B);
}
