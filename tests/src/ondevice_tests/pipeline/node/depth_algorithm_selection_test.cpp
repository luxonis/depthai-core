#define CATCH_CONFIG_MAIN
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "depthai/common/DeviceModelZoo.hpp"
#include "depthai/pipeline/node/Depth.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"

using dai::DeviceModelZoo;
using dai::node::Depth;
using dai::node::StereoDepth;

namespace dai::node {

struct DepthTestAccess {
    // Test the optional-output contract without connecting a device or building a backend.
    static void setWiredOutputs(Depth& depth, Depth::Algorithm algorithm, Node::Output& depthOutput, Node::Output* left, Node::Output* right) {
        depth.graphBuilt_ = true;
        depth.resolved_.algorithm = algorithm;
        depth.depthOut_ = &depthOutput;
        depth.rectifiedLeftOut_ = left;
        depth.rectifiedRightOut_ = right;
    }

    static StereoPair selectStereoPair(const std::vector<StereoPair>& pairs, const std::optional<StereoPair>& requested) {
        return Depth::selectStereoPair(pairs, requested);
    }

    static std::pair<Depth::Algorithm, Depth::Config> selectBackend(std::optional<std::pair<uint32_t, uint32_t>> resolution,
                                                                    float targetFps,
                                                                    const std::vector<Depth::Algorithm>& supportedAlgorithms,
                                                                    const std::vector<DeviceModelZoo>& modelFilter = {}) {
        const auto selection = Depth::selectBackend(Platform::RVC4, resolution, targetFps, supportedAlgorithms, modelFilter);
        return {selection.algorithm, selection.config};
    }

    static std::pair<uint32_t, uint32_t> nasCameraSize(std::pair<uint32_t, uint32_t> requested, DeviceModelZoo model) {
        return Depth::nasCameraSize(requested, model);
    }

    static std::pair<Depth::Algorithm, Depth::Config> selectNonRvc4Backend(const std::vector<Depth::Algorithm>& supportedAlgorithms) {
        const auto selection = Depth::selectBackend(Platform::RVC2, std::nullopt, 30.f, supportedAlgorithms);
        return {selection.algorithm, selection.config};
    }
};

}  // namespace dai::node

namespace {

const std::vector<Depth::Algorithm> kAllRvc4Backends = {
    Depth::Algorithm::NEURAL,
    Depth::Algorithm::NEURAL_ASSISTED_STEREO,
    Depth::Algorithm::STEREO,
    Depth::Algorithm::GPU_STEREO,
};

const std::vector<Depth::Algorithm> kStereoOnly = {Depth::Algorithm::STEREO};

struct Selection {
    Depth::Algorithm algorithm;
    Depth::Config config;
};

Selection select(std::optional<std::pair<uint32_t, uint32_t>> res,
                 float fps,
                 const std::vector<Depth::Algorithm>& supported = kAllRvc4Backends,
                 const std::vector<DeviceModelZoo>& modelFilter = {}) {
    const auto selected = dai::node::DepthTestAccess::selectBackend(res, fps, supported, modelFilter);
    return {selected.first, selected.second};
}

}  // namespace

TEST_CASE("Depth::getSupportedAlgorithms requires a non-null device", "[Depth]") {
    REQUIRE_THROWS_WITH(Depth::getSupportedAlgorithms(nullptr), Catch::Matchers::ContainsSubstring("requires a device"));
}

TEST_CASE("Depth::getDefaultAlgorithm requires a non-null device", "[Depth]") {
    REQUIRE_THROWS_WITH(Depth::getDefaultAlgorithm(nullptr), Catch::Matchers::ContainsSubstring("requires a device"));
}

TEST_CASE("Depth::selectBackend prefers ToF on non-RVC4 devices without requiring stereo", "[Depth]") {
    for(const auto& supported : {std::vector{Depth::Algorithm::TOF}, std::vector{Depth::Algorithm::STEREO, Depth::Algorithm::TOF}}) {
        const auto selected = dai::node::DepthTestAccess::selectNonRvc4Backend(supported);
        REQUIRE(selected.first == Depth::Algorithm::TOF);
        REQUIRE(std::holds_alternative<std::monostate>(selected.second));
    }
}

TEST_CASE("Depth::selectBackend preserves stereo selection on non-RVC4 devices without ToF", "[Depth]") {
    const auto selected = dai::node::DepthTestAccess::selectNonRvc4Backend(kStereoOnly);
    REQUIRE(selected.first == Depth::Algorithm::STEREO);
    REQUIRE(std::get<StereoDepth::PresetMode>(selected.second) == StereoDepth::PresetMode::FAST_ACCURACY);
}

TEST_CASE("Depth::selectBackend selects ToF on RVC4 without stereo", "[Depth]") {
    const auto sel = select(std::nullopt, 30.f, {Depth::Algorithm::TOF});
    REQUIRE(sel.algorithm == Depth::Algorithm::TOF);
    REQUIRE(std::holds_alternative<std::monostate>(sel.config));
}

TEST_CASE("Depth::selectBackend preserves RVC4 stereo selection when ToF is also available", "[Depth]") {
    const auto sel = select(std::make_pair(640u, 400u), 30.f, {Depth::Algorithm::STEREO, Depth::Algorithm::TOF});
    REQUIRE(sel.algorithm == Depth::Algorithm::STEREO);
    REQUIRE(std::get<StereoDepth::PresetMode>(sel.config) == StereoDepth::PresetMode::FAST_ACCURACY);
}

TEST_CASE("Depth stereo pair selection preserves the default and device metadata", "[Depth][stereo-pair]") {
    const dai::StereoPair first{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, 7.5f, false};
    const dai::StereoPair second{dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_D, 12.f, true};
    const std::vector<dai::StereoPair> pairs{first, second};
    auto requested = std::optional<dai::StereoPair>{};
    auto expected = first;
    SECTION("no override keeps the first pair") {}
    SECTION("a non-default pair uses metadata from the device") {
        requested = dai::StereoPair{second.left, second.right, 999.f, false};
        expected = second;
    }
    const auto selected = dai::node::DepthTestAccess::selectStereoPair(pairs, requested);
    REQUIRE(selected.left == expected.left);
    REQUIRE(selected.right == expected.right);
    REQUIRE(selected.baseline == expected.baseline);
    REQUIRE(selected.isVertical == expected.isVertical);
}

TEST_CASE("Depth stereo pair selection rejects missing and unavailable pairs", "[Depth][stereo-pair]") {
    const dai::StereoPair pair{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C};
    SECTION("no stereo cameras") {
        REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectStereoPair({}, std::nullopt), Catch::Matchers::ContainsSubstring("no stereo camera pair"));
    }
    SECTION("requested pair is not available") {
        const dai::StereoPair requested{dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_D};
        REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectStereoPair({pair}, requested),
                            Catch::Matchers::ContainsSubstring("not reported by Device::getStereoPairs()"));
    }
    SECTION("socket order must match an available pair") {
        const dai::StereoPair reversed{pair.right, pair.left};
        REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectStereoPair({pair}, reversed),
                            Catch::Matchers::ContainsSubstring("not reported by Device::getStereoPairs()"));
    }
}

TEST_CASE("Depth stereo pair overrides can be reset without changing the algorithm", "[Depth][stereo-pair]") {
    const auto depth = Depth::create();
    REQUIRE_FALSE(depth->getRequestedStereoPair().has_value());
    REQUIRE_FALSE(depth->getResolvedStereoPair().has_value());
    const dai::StereoPair pair{dai::CameraBoardSocket::CAM_A, dai::CameraBoardSocket::CAM_D};
    REQUIRE(depth->setStereoPair(pair) == depth);
    depth->build(Depth::Algorithm::STEREO, StereoDepth::PresetMode::DEFAULT);
    REQUIRE(depth->getRequestedStereoPair()->left == pair.left);
    REQUIRE(depth->getRequestedStereoPair()->right == pair.right);
    REQUIRE_FALSE(depth->getResolvedStereoPair().has_value());
    depth->setStereoPair(std::nullopt);
    REQUIRE_FALSE(depth->getRequestedStereoPair().has_value());
    REQUIRE(depth->getRequestedAlgorithm() == Depth::Algorithm::STEREO);
    REQUIRE(std::get<StereoDepth::PresetMode>(*depth->getRequestedConfig()) == StereoDepth::PresetMode::DEFAULT);
}

TEST_CASE("Depth stereo pair setter rejects ambiguous sockets without changing the request", "[Depth][stereo-pair]") {
    const auto depth = Depth::create();
    const dai::StereoPair pair{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C};
    depth->setStereoPair(pair);
    const auto invalid = GENERATE(dai::StereoPair{dai::CameraBoardSocket::AUTO, dai::CameraBoardSocket::CAM_C},
                                  dai::StereoPair{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::AUTO},
                                  dai::StereoPair{dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_B});
    REQUIRE_THROWS_WITH(depth->setStereoPair(invalid), Catch::Matchers::ContainsSubstring("two distinct, explicit camera sockets"));
    REQUIRE(depth->getRequestedStereoPair()->left == pair.left);
    REQUIRE(depth->getRequestedStereoPair()->right == pair.right);
}

TEST_CASE("Depth::selectBackend picks NeuralDepth model whose tensor band fits the user resolution", "[Depth]") {
    struct Case {
        uint32_t w, h;
        float fps;
        DeviceModelZoo expectedModel;
    };
    const std::vector<Case> cases = {
        {640, 400, 30.f, DeviceModelZoo::NEURAL_DEPTH_576X360},
        {640, 400, 10.f, DeviceModelZoo::NEURAL_DEPTH_864X540},
        {640, 400, 15.f, DeviceModelZoo::NEURAL_DEPTH_864X540},
        {1280, 800, 1.5f, DeviceModelZoo::NEURAL_DEPTH_1248X780},
        {1280, 800, 5.f, DeviceModelZoo::NEURAL_DEPTH_1248X780},
        {192, 120, 30.f, DeviceModelZoo::NEURAL_DEPTH_192X120},
    };
    for(const auto& c : cases) {
        INFO("case " << c.w << "x" << c.h << " @" << c.fps);
        const auto sel = select(std::make_pair(c.w, c.h), c.fps);
        REQUIRE(sel.algorithm == Depth::Algorithm::NEURAL);
        REQUIRE(std::get<DeviceModelZoo>(sel.config) == c.expectedModel);
    }
}

TEST_CASE("Depth::selectBackend falls back to NAS when no NeuralDepth model meets FPS but resolution fits stereo", "[Depth]") {
    // 1280x800: no NEURAL tensor band fits; NAS @55 FPS is the first matching profile @30 FPS (required 27).
    const auto sel = select(std::make_pair(1280u, 800u), 30.f);
    REQUIRE(sel.algorithm == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE(std::holds_alternative<std::monostate>(sel.config));
}

TEST_CASE("Depth::selectBackend picks GPUStereo via resolution-fit fallback when target FPS is not met", "[Depth]") {
    SECTION("oversized resolution falls back to highest-FPS profile that fits") {
        // 1920x1440 exceeds every non-GPU backend cap; GPUStereo 2592x1944 @5 FPS is the resolution-fit fallback.
        const auto sel = select(std::make_pair(1920u, 1440u), 30.f);
        REQUIRE(sel.algorithm == Depth::Algorithm::GPU_STEREO);
        REQUIRE(std::holds_alternative<std::monostate>(sel.config));
    }
    SECTION("native sensor resolution above 1280x800 uses the same fallback path") {
        const auto sel = select(std::make_pair(2592u, 1944u), 30.f);
        REQUIRE(sel.algorithm == Depth::Algorithm::GPU_STEREO);
        REQUIRE(std::holds_alternative<std::monostate>(sel.config));
    }
}

TEST_CASE("Depth::selectBackend falls back to FAST_ACCURACY when no backend covers the resolution at all", "[Depth]") {
    const std::vector<Depth::Algorithm> noGpu = {Depth::Algorithm::NEURAL, Depth::Algorithm::NEURAL_ASSISTED_STEREO, Depth::Algorithm::STEREO};
    // 1920x1440 exceeds every non-GPU backend's resolution cap; without GPUStereo the last-resort fallback kicks in.
    const auto sel = select(std::make_pair(1920u, 1440u), 30.f, noGpu);
    REQUIRE(sel.algorithm == Depth::Algorithm::STEREO);
    REQUIRE(std::get<StereoDepth::PresetMode>(sel.config) == StereoDepth::PresetMode::FAST_ACCURACY);
}

TEST_CASE("Depth::selectBackend picks GPUStereo when it is the only backend that fits both FPS and resolution", "[Depth]") {
    const std::vector<Depth::Algorithm> gpuOnly = {Depth::Algorithm::GPU_STEREO};
    SECTION("1280x800 @30fps -> GPUStereo 1280x800 profile") {
        const auto sel = select(std::make_pair(1280u, 800u), 30.f, gpuOnly);
        REQUIRE(sel.algorithm == Depth::Algorithm::GPU_STEREO);
        REQUIRE(std::holds_alternative<std::monostate>(sel.config));
    }
    SECTION("640x400 @34fps -> GPUStereo 640x400 profile (1280x800@30 fails the FPS gate)") {
        // requiredFps = 34 * 0.9 = 30.6; GPUStereo 1280x800@30 fails, 640x400@55 wins.
        const auto sel = select(std::make_pair(640u, 400u), 34.f, gpuOnly);
        REQUIRE(sel.algorithm == Depth::Algorithm::GPU_STEREO);
        REQUIRE(std::holds_alternative<std::monostate>(sel.config));
    }
}

TEST_CASE("Depth::selectBackend rejects NeuralAssistedStereo above its 1280x800 cap", "[Depth]") {
    const std::vector<Depth::Algorithm> nasOnly = {Depth::Algorithm::NEURAL_ASSISTED_STEREO};
    // 1280x1000 exceeds NAS height cap (800).
    const auto sel = select(std::make_pair(1280u, 1000u), 30.f, nasOnly);
    REQUIRE(sel.algorithm == Depth::Algorithm::STEREO);
    REQUIRE(std::get<StereoDepth::PresetMode>(sel.config) == StereoDepth::PresetMode::FAST_ACCURACY);
}

TEST_CASE("Depth::selectBackend without resolution picks largest NeuralDepth meeting FPS", "[Depth]") {
    REQUIRE(std::get<DeviceModelZoo>(select(std::nullopt, 5.f).config) == DeviceModelZoo::NEURAL_DEPTH_1248X780);
    REQUIRE(std::get<DeviceModelZoo>(select(std::nullopt, 30.f).config) == DeviceModelZoo::NEURAL_DEPTH_576X360);
}

TEST_CASE("Depth::selectBackend without NeuralDepth falls through to StereoDepth presets by quality and FPS", "[Depth]") {
    REQUIRE(std::get<StereoDepth::PresetMode>(select(std::nullopt, 15.f, kStereoOnly).config) == StereoDepth::PresetMode::DEFAULT);
    REQUIRE(std::get<StereoDepth::PresetMode>(select(std::nullopt, 30.f, kStereoOnly).config) == StereoDepth::PresetMode::FAST_ACCURACY);
    REQUIRE(std::get<StereoDepth::PresetMode>(select(std::nullopt, 60.f, kStereoOnly).config) == StereoDepth::PresetMode::FAST_ACCURACY);
}

TEST_CASE("Depth::selectBackend honors supportedModels filter for NEURAL rows", "[Depth]") {
    const std::vector<DeviceModelZoo> only = {DeviceModelZoo::NEURAL_DEPTH_480X300, DeviceModelZoo::NEURAL_DEPTH_192X120};
    const auto sel = select(std::make_pair(640u, 400u), 30.f, kAllRvc4Backends, only);
    REQUIRE(sel.algorithm == Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(sel.config) == DeviceModelZoo::NEURAL_DEPTH_480X300);
}

TEST_CASE("Depth rectified outputs require a wired backend", "[Depth][RectifiedOutputs]") {
    auto depth = Depth::create();
    REQUIRE_THROWS_WITH(depth->hasRectifiedOutputs(), Catch::Matchers::ContainsSubstring("attach the node to a pipeline"));
    REQUIRE_THROWS(depth->rectifiedLeft());
    REQUIRE_THROWS(depth->rectifiedRight());
}

TEST_CASE("Depth ToF has no rectified pair and keeps its depth output usable", "[Depth][RectifiedOutputs]") {
    auto depth = Depth::create();
    auto stereo = StereoDepth::create();  // Only owns dummy outputs; no hardware connection.
    dai::node::DepthTestAccess::setWiredOutputs(*depth, Depth::Algorithm::TOF, stereo->depth, nullptr, nullptr);
    REQUIRE_FALSE(depth->hasRectifiedOutputs());
    REQUIRE_THROWS_WITH(depth->rectifiedLeft(), Catch::Matchers::ContainsSubstring("unavailable for the TOF backend"));
    REQUIRE_THROWS_WITH(depth->rectifiedRight(), Catch::Matchers::ContainsSubstring("unavailable for the TOF backend"));
    REQUIRE(depth->getRequestedAlgorithm() == Depth::Algorithm::AUTO);
    REQUIRE(depth->getResolvedAlgorithm() == Depth::Algorithm::TOF);
    REQUIRE(&depth->depth() == &stereo->depth);
    REQUIRE(depth->getNodeMap().empty());  // Querying did not create extra stereo nodes.
}

TEST_CASE("Depth rectified access forwards backend outputs and locks configuration", "[Depth][RectifiedOutputs]") {
    auto depth = Depth::create();
    auto stereo = StereoDepth::create();
    dai::node::DepthTestAccess::setWiredOutputs(*depth, Depth::Algorithm::STEREO, stereo->depth, &stereo->rectifiedLeft, &stereo->rectifiedRight);
    REQUIRE(depth->hasRectifiedOutputs());
    REQUIRE(&depth->rectifiedLeft() == &stereo->rectifiedLeft);
    REQUIRE(&depth->rectifiedRight() == &stereo->rectifiedRight);
    REQUIRE(&depth->depth() == &stereo->depth);
    REQUIRE_THROWS(depth->setAlgorithm(Depth::Algorithm::TOF));
}

TEST_CASE("Depth::nasCameraSize enlarges to the model size and aligns width to 128", "[Depth]") {
    using Size = std::pair<uint32_t, uint32_t>;
    using Access = dai::node::DepthTestAccess;
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_1248X780) == Size{1280, 800});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_1056X660) == Size{1152, 720});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_960X600) == Size{1024, 640});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_864X540) == Size{896, 560});
    REQUIRE(Access::nasCameraSize({960, 600}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1024, 640});
    REQUIRE(Access::nasCameraSize({1280, 800}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1280, 800});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{640, 400});
    REQUIRE(Access::nasCameraSize({1000, 563}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1024, 578});
}

TEST_CASE("Depth::nasCameraSize matches a brute-force reference for random sizes", "[Depth]") {
    using Access = dai::node::DepthTestAccess;
    const auto model = GENERATE(DeviceModelZoo::NEURAL_DEPTH_1248X780, DeviceModelZoo::NEURAL_DEPTH_960X600, DeviceModelZoo::NEURAL_DEPTH_192X120);
    const uint32_t width = GENERATE(take(200, random(1u, 4000u)));
    const uint32_t height = GENERATE(take(5, random(1u, 3000u)));
    CAPTURE(static_cast<int>(model), width, height);
    const auto [modelWidth, modelHeight] = dai::node::NeuralDepth::getInputSize(model);
    const uint64_t w0 = std::max<uint64_t>(width, modelWidth);
    const uint64_t h0 = std::max<uint64_t>(height, modelHeight);
    uint64_t expectedWidth = w0;
    while(expectedWidth % 128 != 0) ++expectedWidth;
    uint64_t expectedHeight = h0;
    if(expectedWidth != w0) {
        expectedHeight = 2;
        while(expectedHeight * w0 < h0 * expectedWidth) expectedHeight += 2;
    }
    REQUIRE(Access::nasCameraSize({width, height}, model) == std::pair<uint32_t, uint32_t>{expectedWidth, expectedHeight});
}
