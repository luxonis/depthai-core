#define CATCH_CONFIG_MAIN
#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <limits>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "depthai/common/DeviceModelZoo.hpp"
#include "depthai/device/Version.hpp"
#include "depthai/pipeline/node/Depth.hpp"
#include "depthai/pipeline/node/NeuralDepth.hpp"
#include "depthai/pipeline/node/StereoDepth.hpp"
#include "utility/CameraFeatures.hpp"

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
                                                                    const std::vector<DeviceModelZoo>& modelFilter = {},
                                                                    bool strict = false,
                                                                    bool allowAnyNeuralSize = false,
                                                                    float cameraFps = 0.f,
                                                                    const std::optional<Version>& osVersion = Version(1, 47, 0)) {
        const auto selection =
            Depth::selectBackend(Platform::RVC4, resolution, targetFps, supportedAlgorithms, modelFilter, strict, allowAnyNeuralSize, cameraFps, osVersion);
        return {selection.algorithm, selection.config};
    }

    static std::pair<uint32_t, uint32_t> nasCameraSize(std::pair<uint32_t, uint32_t> requested, DeviceModelZoo model) {
        return Depth::nasCameraSize(requested, model);
    }

    static std::optional<float> fpsLimit(Depth::Algorithm algorithm,
                                         const Depth::Config& config,
                                         std::pair<uint32_t, uint32_t> resolution,
                                         const std::optional<Version>& osVersion = Version(1, 47, 0)) {
        return Depth::profileFpsLimit(algorithm, config, resolution, osVersion);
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

TEST_CASE("Depth selection errors distinguish camera FPS, processing size and backend limits", "[Depth]") {
    using Catch::Matchers::ContainsSubstring;
    const auto selectPinned = [](std::pair<uint32_t, uint32_t> size, float fps, float cameraFps, const std::vector<Depth::Algorithm>& algorithms) {
        return dai::node::DepthTestAccess::selectBackend(size, fps, algorithms, {}, true, false, cameraFps);
    };
    REQUIRE_THROWS_WITH(selectPinned({1280, 800}, 40.f, 60.f, kAllRvc4Backends),
                        ContainsSubstring("NAS supports this size and FPS") && ContainsSubstring("Configure both cameras at 40 FPS"));
    REQUIRE_THROWS_WITH(selectPinned({1920, 1200}, 40.f, 60.f, kAllRvc4Backends),
                        ContainsSubstring("requested 40 FPS at processing size 1920x1200") && !ContainsSubstring("NAS supports"));
    REQUIRE_THROWS_WITH(selectPinned({1280, 800}, 90.f, 120.f, kAllRvc4Backends), ContainsSubstring("requested 90 FPS") && !ContainsSubstring("NAS supports"));
    REQUIRE_THROWS_WITH(selectPinned({1280, 800}, 40.f, 60.f, kStereoOnly), ContainsSubstring("requested 40 FPS") && !ContainsSubstring("NAS supports"));
    REQUIRE_THROWS_WITH(selectPinned({3000, 2000}, 5.f, 60.f, kAllRvc4Backends),
                        ContainsSubstring("no available algorithm supports processing size 3000x2000") && !ContainsSubstring("NAS supports"));
    REQUIRE_THROWS_WITH(selectPinned({1280, 800}, 90.f, 120.f, {Depth::Algorithm::NEURAL_ASSISTED_STEREO}),
                        ContainsSubstring("requested 90 FPS") && !ContainsSubstring("no available algorithm supports processing size"));
}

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
        {640, 400, 30.f, DeviceModelZoo::NEURAL_DEPTH_864X540},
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

TEST_CASE("Depth::selectBackend selects the largest fitting model from the legacy NeuralDepth catalog", "[Depth]") {
    const std::vector<DeviceModelZoo> models = {
        DeviceModelZoo::NEURAL_DEPTH_768X480,
        DeviceModelZoo::NEURAL_DEPTH_576X360,
        DeviceModelZoo::NEURAL_DEPTH_480X300,
        DeviceModelZoo::NEURAL_DEPTH_384X240,
    };
    const auto selected = dai::node::DepthTestAccess::selectBackend(std::make_pair(640u, 400u), 30.f, kAllRvc4Backends, models, true);
    REQUIRE(selected.first == Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(selected.second) == DeviceModelZoo::NEURAL_DEPTH_768X480);
}

TEST_CASE("Depth::selectBackend falls back to NAS when no NeuralDepth model meets FPS but resolution fits stereo", "[Depth]") {
    // 1280x800 @60 FPS (required 54): the fastest fitting NEURAL model is 960x600 @38; NAS @60 FPS is the first match.
    const auto sel = select(std::make_pair(1280u, 800u), 60.f);
    REQUIRE(sel.algorithm == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE(std::holds_alternative<std::monostate>(sel.config));
}

TEST_CASE("Depth::selectBackend skips NAS above the default NAS model FPS limit", "[Depth]") {
    REQUIRE(select(std::make_pair(1280u, 800u), 61.f).algorithm != Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(std::make_pair(1280u, 800u), 61.f, kAllRvc4Backends, {}, true),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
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
    REQUIRE_THROWS_WITH(select(std::make_pair(1280u, 1000u), 30.f, nasOnly), Catch::Matchers::ContainsSubstring("no available algorithm"));
    REQUIRE_THROWS_WITH(select(std::make_pair(1280u, 1000u), 30.f, nasOnly), Catch::Matchers::ContainsSubstring("1280x1000"));
}

TEST_CASE("Depth::selectBackend without resolution picks largest NeuralDepth meeting FPS", "[Depth]") {
    REQUIRE(std::get<DeviceModelZoo>(select(std::nullopt, 5.f).config) == DeviceModelZoo::NEURAL_DEPTH_1248X780);
    REQUIRE(std::get<DeviceModelZoo>(select(std::nullopt, 30.f).config) == DeviceModelZoo::NEURAL_DEPTH_1056X660);
}

TEST_CASE("Depth::selectBackend uses the older NeuralDepth FPS limits below OS 1.47 or for an unknown OS", "[Depth][FpsProfile]") {
    const std::vector<Depth::Algorithm> neuralOnly = {Depth::Algorithm::NEURAL};
    const auto selectOn = [](const std::optional<dai::Version>& osVersion,
                             std::optional<std::pair<uint32_t, uint32_t>> resolution,
                             float fps,
                             const std::vector<Depth::Algorithm>& algorithms,
                             bool pinned,
                             bool anyNeuralSize) {
        return dai::node::DepthTestAccess::selectBackend(resolution, fps, algorithms, {}, pinned, anyNeuralSize, 0.f, osVersion);
    };
    const auto modelOf = [](const std::pair<Depth::Algorithm, Depth::Config>& selection) {
        REQUIRE(selection.first == Depth::Algorithm::NEURAL);
        return std::get<DeviceModelZoo>(selection.second);
    };
    const auto largestModelLimit = [](const std::optional<dai::Version>& osVersion) {
        return dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::NEURAL, DeviceModelZoo::NEURAL_DEPTH_1248X780, std::make_pair(1248u, 780u), osVersion);
    };

    for(const auto& osVersion :
        {std::optional<dai::Version>{}, std::optional<dai::Version>{dai::Version(1, 35, 0)}, std::optional<dai::Version>{dai::Version(1, 46, 9)}}) {
        CAPTURE(osVersion ? osVersion->toStringSemver() : std::string("unknown"));
        REQUIRE(modelOf(selectOn(osVersion, std::make_pair(640u, 400u), 30.f, neuralOnly, true, true)) == DeviceModelZoo::NEURAL_DEPTH_576X360);
        REQUIRE(modelOf(selectOn(osVersion, std::nullopt, 30.f, neuralOnly, false, false)) == DeviceModelZoo::NEURAL_DEPTH_576X360);
        REQUIRE(selectOn(osVersion, std::make_pair(1280u, 800u), 30.f, kAllRvc4Backends, false, false).first == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
        REQUIRE(modelOf(selectOn(osVersion, std::make_pair(1248u, 780u), 20.f, neuralOnly, true, true)) == DeviceModelZoo::NEURAL_DEPTH_768X480);
        REQUIRE(largestModelLimit(osVersion) == 8.5f);
    }
    const dai::Version measuredOs(1, 47, 0);
    REQUIRE(modelOf(selectOn(measuredOs, std::make_pair(640u, 400u), 30.f, neuralOnly, true, true)) == DeviceModelZoo::NEURAL_DEPTH_864X540);
    REQUIRE(modelOf(selectOn(measuredOs, std::nullopt, 30.f, neuralOnly, false, false)) == DeviceModelZoo::NEURAL_DEPTH_1056X660);
    REQUIRE(modelOf(selectOn(measuredOs, std::make_pair(1280u, 800u), 30.f, kAllRvc4Backends, false, false)) == DeviceModelZoo::NEURAL_DEPTH_1056X660);
    REQUIRE(modelOf(selectOn(measuredOs, std::make_pair(1248u, 780u), 20.f, neuralOnly, true, true)) == DeviceModelZoo::NEURAL_DEPTH_1248X780);
    REQUIRE(largestModelLimit(measuredOs) == 20.f);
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

TEST_CASE("Depth::nasCameraSize enlarges to the model size and aligns width to 128 and height to 4", "[Depth]") {
    using Size = std::pair<uint32_t, uint32_t>;
    using Access = dai::node::DepthTestAccess;
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_1248X780) == Size{1280, 800});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_1056X660) == Size{1152, 720});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_960X600) == Size{1024, 640});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_864X540) == Size{896, 560});
    REQUIRE(Access::nasCameraSize({960, 600}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1024, 640});
    REQUIRE(Access::nasCameraSize({1280, 800}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1280, 800});
    REQUIRE(Access::nasCameraSize({640, 400}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{640, 400});
    REQUIRE(Access::nasCameraSize({1000, 563}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{1024, 580});
    REQUIRE(Access::nasCameraSize({640, 401}, DeviceModelZoo::NEURAL_DEPTH_NANO) == Size{640, 404});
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
    uint64_t expectedHeight = 4;
    while(expectedHeight * w0 < h0 * expectedWidth) expectedHeight += 4;
    REQUIRE(Access::nasCameraSize({width, height}, model) == std::pair<uint32_t, uint32_t>{expectedWidth, expectedHeight});
}

TEST_CASE("Depth neural FPS profiles honor every advertised FPS and tensor band", "[Depth][FpsProfile][adversarial]") {
    struct Profile {
        DeviceModelZoo model;
        uint32_t width;
        uint32_t height;
        float maxFps;
    };
    const std::vector<Profile> profiles = {
        {DeviceModelZoo::NEURAL_DEPTH_1248X780, 1248, 780, 20.f},
        {DeviceModelZoo::NEURAL_DEPTH_1056X660, 1056, 660, 30.f},
        {DeviceModelZoo::NEURAL_DEPTH_960X600, 960, 600, 38.f},
        {DeviceModelZoo::NEURAL_DEPTH_864X540, 864, 540, 45.f},
        {DeviceModelZoo::NEURAL_DEPTH_768X480, 768, 480, 60.f},
        {DeviceModelZoo::NEURAL_DEPTH_576X360, 576, 360, 60.f},
        {DeviceModelZoo::NEURAL_DEPTH_480X300, 480, 300, 60.f},
        {DeviceModelZoo::NEURAL_DEPTH_384X240, 384, 240, 60.f},
        {DeviceModelZoo::NEURAL_DEPTH_288X180, 288, 180, 60.f},
        {DeviceModelZoo::NEURAL_DEPTH_192X120, 192, 120, 60.f},
    };

    for(const auto& p : profiles) {
        INFO("model=" << static_cast<unsigned>(p.model) << " maxFps=" << p.maxFps);
        // Restrict candidates to this supported model so priority cannot mask a bad row.
        // Strict selection is an explicit FPS, so no safety margin applies.
        const float targetFps = p.maxFps;
        const uint32_t minW = static_cast<uint32_t>(static_cast<float>(p.width) / 1.4142135f);
        const uint32_t maxW = static_cast<uint32_t>(static_cast<float>(p.width) * 1.4142135f);
        const uint32_t minH = static_cast<uint32_t>(static_cast<float>(p.height) / 1.4142135f);
        const uint32_t maxH = static_cast<uint32_t>(static_cast<float>(p.height) * 1.4142135f);
        for(const auto& resolution : {std::make_pair(minW, minH), std::make_pair(p.width, p.height), std::make_pair(maxW, maxH)}) {
            CAPTURE(resolution.first, resolution.second);
            const auto selected = dai::node::DepthTestAccess::selectBackend(resolution, targetFps, {Depth::Algorithm::NEURAL}, {p.model}, true);
            REQUIRE(selected.first == Depth::Algorithm::NEURAL);
            REQUIRE(std::get<DeviceModelZoo>(selected.second) == p.model);
        }

        // Above the exact capacity, strict mode must reject this sole available neural row.
        REQUIRE_THROWS(
            dai::node::DepthTestAccess::selectBackend(std::make_pair(p.width, p.height), p.maxFps + 0.2f, {Depth::Algorithm::NEURAL}, {p.model}, true));
    }
}

TEST_CASE("Depth FPS selector rejects impossible strict requests and handles nonfinite FPS conservatively", "[Depth][FpsProfile][adversarial]") {
    const auto neuralOnly = std::vector<Depth::Algorithm>{Depth::Algorithm::NEURAL};
    const auto onlyLargeModel = std::vector<DeviceModelZoo>{DeviceModelZoo::NEURAL_DEPTH_1248X780};

    // Unknown model catalogs must not accidentally select an unsupported neural model.
    REQUIRE_THROWS(dai::node::DepthTestAccess::selectBackend(std::make_pair(640u, 400u), 10.f, neuralOnly, {DeviceModelZoo::TOF_NEURAL_FUSION_672X804}, true));

    // Strict mode is defined for an impossible FPS+resolution pair; ensure the requested resolution
    // is covered by the candidate model so only FPS causes the failure.
    REQUIRE_THROWS(dai::node::DepthTestAccess::selectBackend(std::make_pair(1280u, 800u), 1000.f, neuralOnly, onlyLargeModel, true));
    REQUIRE_THROWS(dai::node::DepthTestAccess::selectBackend(std::make_pair(100000u, 100000u), 30.f, neuralOnly, onlyLargeModel, true));

    // Existing targetFpsWithDefault behavior maps NaN, zero, and negative values to the 30 FPS default.
    for(float fps : {std::numeric_limits<float>::quiet_NaN(), 0.f, -1.f, -std::numeric_limits<float>::infinity()}) {
        INFO("fps=" << fps);
        const auto result = dai::node::DepthTestAccess::selectBackend(std::nullopt, fps, neuralOnly, {DeviceModelZoo::NEURAL_DEPTH_576X360}, true);
        REQUIRE(result.first == Depth::Algorithm::NEURAL);
        REQUIRE(std::get<DeviceModelZoo>(result.second) == DeviceModelZoo::NEURAL_DEPTH_576X360);
    }
    REQUIRE_THROWS(dai::node::DepthTestAccess::selectBackend(
        std::make_pair(864u, 540u), std::numeric_limits<float>::infinity(), neuralOnly, {DeviceModelZoo::NEURAL_DEPTH_576X360}, true));
}

TEST_CASE("Depth never falls back to an unavailable backend", "[Depth][FpsProfile][adversarial]") {
    const std::vector<Depth::Algorithm> neuralOnly = {Depth::Algorithm::NEURAL};
    const std::vector<DeviceModelZoo> noUsableModel = {DeviceModelZoo::TOF_NEURAL_FUSION_672X804};
    REQUIRE_THROWS_WITH(select(std::make_pair(640u, 400u), 10.f, neuralOnly, noUsableModel), Catch::Matchers::ContainsSubstring("no available algorithm"));
    REQUIRE_THROWS(select(std::nullopt, 30.f, {}));
    // Available EVA still provides the existing best-effort FPS fallback.
    REQUIRE(select(std::make_pair(640u, 400u), 100.f, kStereoOnly).algorithm == Depth::Algorithm::STEREO);
}

TEST_CASE("Pinned AUTO rejects stereo-only hardware below the requested FPS", "[Depth][FpsProfile]") {
    const auto resolution = std::make_pair(640u, 400u);
    const auto bestEffort = dai::node::DepthTestAccess::selectBackend(resolution, 60.f, kStereoOnly);
    REQUIRE(bestEffort.first == Depth::Algorithm::STEREO);
    REQUIRE_THROWS_AS(dai::node::DepthTestAccess::selectBackend(resolution, 60.f, kStereoOnly, {}, true), std::runtime_error);
}

TEST_CASE("Explicit FPS above every backend profile is rejected, never downgraded", "[Depth][ExplicitFps]") {
    for(const auto& resolution : {std::optional<std::pair<uint32_t, uint32_t>>{}, std::optional{std::make_pair(640u, 400u)}}) {
        REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(resolution, 1000.f, kAllRvc4Backends, {}, true, true),
                            Catch::Matchers::ContainsSubstring("no available algorithm"));
    }
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(std::make_pair(1920u, 1440u), 30.f, kAllRvc4Backends, {}, true),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
    // Unpinned FPS keeps the best-effort fallback.
    REQUIRE_NOTHROW(dai::node::DepthTestAccess::selectBackend(std::nullopt, 1000.f, kAllRvc4Backends, {}, false));
}

TEST_CASE("Explicit FPS drops the selection safety margin", "[Depth][ExplicitFps]") {
    // The 1248x780 model tops out at 20 FPS. The margin lets an inferred 21 FPS pick it (20 >= 21 * 0.9),
    // but an explicitly requested 21 FPS must move to a model that can serve it.
    const std::vector<Depth::Algorithm> neuralOnly = {Depth::Algorithm::NEURAL};
    const auto exact = dai::node::DepthTestAccess::selectBackend(std::nullopt, 21.f, neuralOnly, {}, true);
    REQUIRE(std::get<DeviceModelZoo>(exact.second) == DeviceModelZoo::NEURAL_DEPTH_1056X660);
    const auto margin = dai::node::DepthTestAccess::selectBackend(std::nullopt, 21.f, neuralOnly, {}, false);
    REQUIRE(std::get<DeviceModelZoo>(margin.second) == DeviceModelZoo::NEURAL_DEPTH_1248X780);
}

TEST_CASE("Explicit FPS selects what the same inferred FPS selects at the camera size", "[Depth][ExplicitFps]") {
    // A catalog without the 1056x660 model has no NeuralDepth row for a 1280x800 camera at 30 FPS.
    const std::vector<DeviceModelZoo> catalog = {DeviceModelZoo::NEURAL_DEPTH_768X480, DeviceModelZoo::NEURAL_DEPTH_576X360};
    const auto camera = std::make_pair(1280u, 800u);
    const auto inferred = dai::node::DepthTestAccess::selectBackend(camera, 30.f, kAllRvc4Backends, catalog, false);
    const auto pinned = dai::node::DepthTestAccess::selectBackend(camera, 30.f, kAllRvc4Backends, catalog, true, true);
    REQUIRE(inferred.first == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    REQUIRE(pinned == inferred);
    // Only when nothing serves the FPS at the camera size may NeuralDepth choose another tensor size.
    const std::vector<Depth::Algorithm> noNas = {Depth::Algorithm::NEURAL, Depth::Algorithm::STEREO, Depth::Algorithm::GPU_STEREO};
    const auto neural = dai::node::DepthTestAccess::selectBackend(camera, 60.f, noNas, catalog, true, true);
    REQUIRE(neural.first == Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(neural.second) == DeviceModelZoo::NEURAL_DEPTH_768X480);
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(camera, 60.f, noNas, catalog, true, false),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
}

TEST_CASE("AUTO accepts NAS up to the FPS limit of explicit NAS", "[Depth][ExplicitFps]") {
    const auto camera = std::make_pair(1280u, 800u);
    for(const float fps : {56.f, 58.f, 60.f}) {
        CAPTURE(fps);
        REQUIRE(dai::node::DepthTestAccess::selectBackend(camera, fps, kAllRvc4Backends, {}, true).first == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
        REQUIRE(dai::node::DepthTestAccess::selectBackend(camera, fps, kAllRvc4Backends, {}, true, true).first == Depth::Algorithm::NEURAL_ASSISTED_STEREO);
    }
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(camera, 61.f, kAllRvc4Backends, {}, true, true),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
}

TEST_CASE("Explicit FPS selection uses the processing size that non-neural backends will receive", "[Depth][ExplicitFps]") {
    const std::vector<Depth::Algorithm> nonNeural = {Depth::Algorithm::NEURAL_ASSISTED_STEREO, Depth::Algorithm::STEREO, Depth::Algorithm::GPU_STEREO};
    const auto largeSensor = std::make_pair(2592u, 1944u);
    // NAS fits the FPS but cannot process this camera size; GPU can serve both constraints.
    REQUIRE(dai::node::DepthTestAccess::selectBackend(largeSensor, 5.f, nonNeural, {}, true, true).first == Depth::Algorithm::GPU_STEREO);
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(largeSensor, 30.f, nonNeural, {}, true, true),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
    // A NeuralDepth tensor does not depend on the camera size.
    const auto neural = dai::node::DepthTestAccess::selectBackend(largeSensor, 30.f, kAllRvc4Backends, {}, true, true);
    REQUIRE(neural.first == Depth::Algorithm::NEURAL);
    REQUIRE(std::get<DeviceModelZoo>(neural.second) == DeviceModelZoo::NEURAL_DEPTH_1056X660);
}

TEST_CASE("Depth and Camera use the same bounded full-FOV sensor mode", "[Depth][ExplicitFps]") {
    dai::CameraFeatures features;
    features.width = 8000;
    features.height = 6000;
    auto addMode = [&](int32_t width, int32_t height, dai::Rect fov) {
        dai::CameraSensorConfig config;
        config.width = width;
        config.height = height;
        config.type = dai::CameraSensorType::COLOR;
        config.fov = fov;
        features.configs.push_back(config);
    };
    const dai::Rect fullFov(0.f, 0.f, 1.f, 1.f, true);
    addMode(8000, 6000, fullFov);
    addMode(1920, 1440, fullFov);
    addMode(4000, 3000, dai::Rect(0.25f, 0.25f, 0.5f, 0.5f, true));
    const auto processingSize = dai::utility::findDefaultFullResolutionSize(features);
    REQUIRE(processingSize == std::make_pair(1920u, 1440u));
    const auto selected = dai::node::DepthTestAccess::selectBackend(
        processingSize, 5.f, {Depth::Algorithm::NEURAL_ASSISTED_STEREO, Depth::Algorithm::GPU_STEREO}, {}, true, true);
    REQUIRE(selected.first == Depth::Algorithm::GPU_STEREO);
    features.configs.erase(features.configs.begin() + 1);
    REQUIRE_FALSE(dai::utility::findDefaultFullResolutionSize(features));
}

TEST_CASE("Profile FPS limits follow the config and processing size", "[Depth][ExplicitFps]") {
    REQUIRE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::GPU_STEREO, std::monostate{}, std::make_pair(640u, 400u)) == 55.f);
    REQUIRE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::GPU_STEREO, std::monostate{}, std::make_pair(1920u, 1440u)) == 5.f);
    REQUIRE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::NEURAL, DeviceModelZoo::NEURAL_DEPTH_1248X780, std::make_pair(1248u, 780u)) == 20.f);
    REQUIRE_FALSE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::TOF, std::monostate{}, std::make_pair(640u, 480u)));
    // Every RVC4 StereoDepth preset runs profiled settings, so the fastest StereoDepth row bounds it.
    for(const auto preset : {StereoDepth::PresetMode::DEFAULT, StereoDepth::PresetMode::FACE, StereoDepth::PresetMode::FAST_ACCURACY}) {
        REQUIRE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::STEREO, preset, std::make_pair(640u, 400u)) == 30.f);
    }
    REQUIRE_FALSE(dai::node::DepthTestAccess::fpsLimit(Depth::Algorithm::STEREO, StereoDepth::PresetMode::DEFAULT, std::make_pair(1920u, 1080u)));
}

TEST_CASE("AUTO skips stereo profiles whose width is not aligned", "[Depth][ExplicitFps]") {
    const auto size = std::make_pair(648u, 400u);
    const std::vector<Depth::Algorithm> supported = {Depth::Algorithm::STEREO, Depth::Algorithm::GPU_STEREO};
    REQUIRE(dai::node::DepthTestAccess::selectBackend(size, 5.f, supported, {}, true).first == Depth::Algorithm::GPU_STEREO);
    REQUIRE_THROWS_WITH(dai::node::DepthTestAccess::selectBackend(size, 5.f, kStereoOnly, {}, true),
                        Catch::Matchers::ContainsSubstring("no available algorithm"));
}

TEST_CASE("Pinned FPS selection only returns backends whose profile serves the request", "[Depth][ExplicitFps][property]") {
    std::mt19937 rng(Catch::getSeed());  // replay a failure with --rng-seed
    const std::vector<Depth::Algorithm> backends = {
        Depth::Algorithm::NEURAL, Depth::Algorithm::NEURAL_ASSISTED_STEREO, Depth::Algorithm::STEREO, Depth::Algorithm::GPU_STEREO};
    std::vector<DeviceModelZoo> models;
    for(int m = 0; m <= static_cast<int>(DeviceModelZoo::TOF_NEURAL_FUSION_672X804); ++m) models.push_back(static_cast<DeviceModelZoo>(m));
    auto pick = [&](const auto& all) {
        std::decay_t<decltype(all)> subset;
        for(const auto& item : all) {
            if(rng() % 2) subset.push_back(item);
        }
        return subset;
    };
    std::uniform_int_distribution<uint32_t> side(0, 3000);
    std::uniform_real_distribution<float> fpsDist(0.5f, 80.f);
    for(int i = 0; i < 20000; ++i) {
        const auto supported = pick(backends);
        const auto filter = pick(models);
        std::optional<std::pair<uint32_t, uint32_t>> resolution;
        if(rng() % 4) resolution = std::make_pair(side(rng) & ~(rng() % 2 ? 15u : 0u), side(rng));
        const float fps = fpsDist(rng);
        const bool anyNeuralSize = rng() % 2;
        CAPTURE(i, fps, anyNeuralSize, resolution, supported.size(), filter.size());

        std::optional<std::pair<Depth::Algorithm, Depth::Config>> pinned;
        try {
            pinned = dai::node::DepthTestAccess::selectBackend(resolution, fps, supported, filter, true, anyNeuralSize);
        } catch(const std::runtime_error&) {
        }
        if(std::find(supported.begin(), supported.end(), Depth::Algorithm::STEREO) != supported.end()) {
            REQUIRE_NOTHROW(dai::node::DepthTestAccess::selectBackend(resolution, fps, supported, filter, false));
        }
        if(!pinned) continue;
        REQUIRE(std::find(supported.begin(), supported.end(), pinned->first) != supported.end());
        // A lower pinned FPS must still be servable.
        REQUIRE_NOTHROW(dai::node::DepthTestAccess::selectBackend(resolution, fps / 2.f, supported, filter, true, anyNeuralSize));
        if(pinned->first == Depth::Algorithm::NEURAL) {
            const auto model = std::get<DeviceModelZoo>(pinned->second);
            REQUIRE((filter.empty() || std::find(filter.begin(), filter.end(), model) != filter.end()));
            const auto tensor = dai::node::NeuralDepth::getInputSize(model);
            const auto limit = dai::node::DepthTestAccess::fpsLimit(
                Depth::Algorithm::NEURAL, model, std::make_pair(static_cast<uint32_t>(tensor.first), static_cast<uint32_t>(tensor.second)));
            REQUIRE(limit.value_or(0.f) >= fps);
        } else if(resolution) {
            REQUIRE(dai::node::DepthTestAccess::fpsLimit(pinned->first, pinned->second, *resolution).value_or(0.f) >= fps);
        }
        if(anyNeuralSize) {
            // The size-independent NeuralDepth pass never overrides a backend that serves the processing size.
            std::optional<std::pair<Depth::Algorithm, Depth::Config>> sizeBound;
            try {
                sizeBound = dai::node::DepthTestAccess::selectBackend(resolution, fps, supported, filter, true, false);
            } catch(const std::runtime_error&) {
            }
            REQUIRE((sizeBound ? *sizeBound == *pinned : pinned->first == Depth::Algorithm::NEURAL));
        }
    }
}
