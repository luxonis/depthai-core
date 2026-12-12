#include <array>
#include <catch2/catch_all.hpp>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"
#include "nn_archive_test_utils.hpp"

using namespace Catch::Matchers;

// Covers what the NeuralNetwork, DetectionNetwork and SpatialDetectionNetwork camera builds write into the ImgFrameCapability
// that they request from the camera, for each combination of NNArchive preprocessing.resize_mode and build arguments.
// The builds only create the pipeline. The pipeline is never started, so nothing runs on the device and the quasi archives below hold
// no real model: an empty file, or for RVC2NG only the header that identifies its model format.

namespace {

enum class NodeType { NEURAL_NETWORK, DETECTION_NETWORK, SPATIAL_DETECTION_NETWORK };
constexpr std::array<NodeType, 3> ALL_NODES = {NodeType::NEURAL_NETWORK, NodeType::DETECTION_NETWORK, NodeType::SPATIAL_DETECTION_NETWORK};

const char* nodeName(NodeType node) {
    switch(node) {
        case NodeType::NEURAL_NETWORK:
            return "NeuralNetwork";
        case NodeType::DETECTION_NETWORK:
            return "DetectionNetwork";
        case NodeType::SPATIAL_DETECTION_NETWORK:
            return "SpatialDetectionNetwork";
    }
    return "unknown";
}

// The model a platform supports, and the frame type a camera build requests when the archive does not set dai_type.
struct QuasiModel {
    dai::Platform platform;
    std::string file;
    std::string data;
    dai::ImgFrame::Type defaultType;
};
const std::array<QuasiModel, 2> QUASI_MODELS = {{
    {dai::Platform::RVC4, "quasi.dlc", "", dai::ImgFrame::Type::BGR888i},
    {dai::Platform::RVC2NG, "quasi.bin", nn_archive_test::rvc2ngHeader, dai::ImgFrame::Type::BGR888p},
}};

dai::NNArchive quasiArchive(const QuasiModel& model, const std::optional<std::string>& resizeMode) {
    return nn_archive_test::loadQuasiArchive(model.file, resizeMode, model.data);
}

// The quasi model of the device's platform. Skips the test on a platform without one.
const QuasiModel& deviceModel(dai::Pipeline& pipeline) {
    auto device = pipeline.getDefaultDevice();
    REQUIRE(device != nullptr);
    for(const auto& model : QUASI_MODELS) {
        if(model.platform == device->getPlatform()) return model;
    }
    SKIP("No quasi archive for " << device->getPlatformAsString());
    throw std::logic_error("unreachable");
}

// SpatialDetectionNetwork aligns depth to the network input, which RVC2NG does not support yet.
std::vector<NodeType> nodesFor(dai::Platform platform) {
    if(platform == dai::Platform::RVC2NG) return {NodeType::NEURAL_NETWORK, NodeType::DETECTION_NETWORK};
    return {ALL_NODES.begin(), ALL_NODES.end()};
}

dai::ImgFrameCapability buildWithFps(dai::Pipeline& pipeline,
                                     const std::shared_ptr<dai::node::Camera>& camera,
                                     NodeType node,
                                     const dai::NNArchive& archive,
                                     std::optional<float> fps,
                                     std::optional<dai::ImgResizeMode> resizeMode) {
    const auto requestCount = camera->properties.outputRequests.size();
    switch(node) {
        case NodeType::NEURAL_NETWORK:
            pipeline.create<dai::node::NeuralNetwork>()->build(camera, archive, fps, resizeMode);
            break;
        case NodeType::DETECTION_NETWORK:
            pipeline.create<dai::node::DetectionNetwork>()->build(camera, archive, fps, resizeMode);
            break;
        case NodeType::SPATIAL_DETECTION_NETWORK:
            pipeline.create<dai::node::SpatialDetectionNetwork>()->build(camera, pipeline.create<dai::node::StereoDepth>(), archive, fps, resizeMode);
            break;
    }
    REQUIRE(camera->properties.outputRequests.size() == requestCount + 1);
    return camera->properties.outputRequests.back();
}

dai::ImgFrameCapability buildWithCapability(dai::Pipeline& pipeline,
                                            const std::shared_ptr<dai::node::Camera>& camera,
                                            NodeType node,
                                            const dai::NNArchive& archive,
                                            const dai::ImgFrameCapability& capability) {
    const auto requestCount = camera->properties.outputRequests.size();
    switch(node) {
        case NodeType::NEURAL_NETWORK:
            pipeline.create<dai::node::NeuralNetwork>()->build(camera, archive, capability);
            break;
        case NodeType::DETECTION_NETWORK:
            pipeline.create<dai::node::DetectionNetwork>()->build(camera, archive, capability);
            break;
        case NodeType::SPATIAL_DETECTION_NETWORK:
            pipeline.create<dai::node::SpatialDetectionNetwork>()->build(camera, pipeline.create<dai::node::StereoDepth>(), archive, capability);
            break;
    }
    REQUIRE(camera->properties.outputRequests.size() == requestCount + 1);
    return camera->properties.outputRequests.back();
}

// Decision matrix: fields that every camera build sets in the same way (getFrameCapability)
// | Field | Value                                                                                  |
// |-------|----------------------------------------------------------------------------------------|
// | size  | The archive input width x height. If the archive does not give them, the build stops.  |
// | type  | The archive dai_type if it is set. Else BGR888p on RVC2/RVC3/RVC2NG, BGR888i on RVC4.  |
void requireArchiveSizeAndType(const dai::ImgFrameCapability& request, const QuasiModel& model) {
    REQUIRE(request.size.value.has_value());
    REQUIRE(std::get<std::pair<uint32_t, uint32_t>>(*request.size.value) == std::make_pair(nn_archive_test::INPUT_WIDTH, nn_archive_test::INPUT_HEIGHT));
    REQUIRE(request.type == model.defaultType);
}

}  // namespace

// | Archive resize_mode | resizeMode argument | Result in ImgFrameCapability |
// |---------------------|---------------------|------------------------------|
// | not set             | not set             | CROP                         |
// | not set             | X                   | X                            |
// | A                   | not set             | A                            |
// | A                   | X                   | X                            |
TEST_CASE("Camera fps build: resize mode is the argument, else the archive resize_mode, else CROP") {
    dai::Pipeline pipeline;
    const auto& model = deviceModel(pipeline);
    const auto archiveUnset = quasiArchive(model, std::nullopt);
    const auto archiveLetterbox = quasiArchive(model, "LETTERBOX");
    auto camera = pipeline.create<dai::node::Camera>()->build();

    struct Row {
        const char* label;
        const dai::NNArchive& archive;
        std::optional<dai::ImgResizeMode> argument;
        dai::ImgResizeMode expected;
    };
    const std::array<Row, 5> rows = {{
        {"archive not set, argument not set", archiveUnset, std::nullopt, dai::ImgResizeMode::CROP},
        {"archive not set, argument STRETCH", archiveUnset, dai::ImgResizeMode::STRETCH, dai::ImgResizeMode::STRETCH},
        {"archive LETTERBOX, argument not set", archiveLetterbox, std::nullopt, dai::ImgResizeMode::LETTERBOX},
        {"archive LETTERBOX, argument STRETCH", archiveLetterbox, dai::ImgResizeMode::STRETCH, dai::ImgResizeMode::STRETCH},
        {"archive LETTERBOX, argument CROP", archiveLetterbox, dai::ImgResizeMode::CROP, dai::ImgResizeMode::CROP},
    }};

    for(auto node : nodesFor(model.platform)) {
        for(const auto& row : rows) {
            INFO(nodeName(node) << ": " << row.label);
            const auto request = buildWithFps(pipeline, camera, node, row.archive, std::nullopt, row.argument);
            REQUIRE(request.resizeMode == row.expected);
            requireArchiveSizeAndType(request, model);
        }
    }
}

// | Archive resize_mode | capability.resizeMode        | Result in ImgFrameCapability |
// |---------------------|------------------------------|------------------------------|
// | any                 | not changed (default CROP)   | CROP                         |
// | any                 | X                            | X                            |
TEST_CASE("Camera capability build: resize mode is the capability value and the archive resize_mode is not used") {
    dai::Pipeline pipeline;
    const auto& model = deviceModel(pipeline);
    const auto archiveUnset = quasiArchive(model, std::nullopt);
    const auto archiveLetterbox = quasiArchive(model, "LETTERBOX");
    auto camera = pipeline.create<dai::node::Camera>()->build();

    dai::ImgFrameCapability defaultCapability;
    dai::ImgFrameCapability stretchCapability;
    stretchCapability.resizeMode = dai::ImgResizeMode::STRETCH;

    struct Row {
        const char* label;
        const dai::NNArchive& archive;
        const dai::ImgFrameCapability& capability;
        dai::ImgResizeMode expected;
    };
    const std::array<Row, 4> rows = {{
        {"archive not set, capability not changed", archiveUnset, defaultCapability, dai::ImgResizeMode::CROP},
        {"archive not set, capability STRETCH", archiveUnset, stretchCapability, dai::ImgResizeMode::STRETCH},
        {"archive LETTERBOX, capability not changed", archiveLetterbox, defaultCapability, dai::ImgResizeMode::CROP},
        {"archive LETTERBOX, capability STRETCH", archiveLetterbox, stretchCapability, dai::ImgResizeMode::STRETCH},
    }};

    for(auto node : nodesFor(model.platform)) {
        for(const auto& row : rows) {
            INFO(nodeName(node) << ": " << row.label);
            const auto request = buildWithCapability(pipeline, camera, node, row.archive, row.capability);
            REQUIRE(request.resizeMode == row.expected);
            requireArchiveSizeAndType(request, model);
        }
    }
}

// | Build   | fps                        | enableUndistortion | alphaScaling, ispOutput    |
// |---------|----------------------------|--------------------|----------------------------|
// | NN fps  | fps argument, else not set | not set            | default (nullopt, false)   |
// | DN fps  | same as NN fps             | not set            | default                    |
// | SDN fps | fps argument, else not set | true               | default                    |
TEST_CASE("Camera fps build: fps comes from the argument, undistortion is set only by SpatialDetectionNetwork") {
    dai::Pipeline pipeline;
    const auto& model = deviceModel(pipeline);
    const auto archive = quasiArchive(model, std::nullopt);
    auto camera = pipeline.create<dai::node::Camera>()->build();

    for(auto node : nodesFor(model.platform)) {
        INFO(nodeName(node));
        const std::optional<bool> expectedUndistortion = node == NodeType::SPATIAL_DETECTION_NETWORK ? std::optional<bool>(true) : std::nullopt;

        const auto withoutFps = buildWithFps(pipeline, camera, node, archive, std::nullopt, std::nullopt);
        REQUIRE_FALSE(withoutFps.fps.value.has_value());
        REQUIRE(withoutFps.enableUndistortion == expectedUndistortion);
        REQUIRE_FALSE(withoutFps.alphaScaling.has_value());
        REQUIRE_FALSE(withoutFps.ispOutput);

        const auto withFps = buildWithFps(pipeline, camera, node, archive, 15.0f, std::nullopt);
        REQUIRE(withFps.fps.value.has_value());
        REQUIRE(std::get<float>(*withFps.fps.value) == 15.0f);
        REQUIRE(withFps.enableUndistortion == expectedUndistortion);
        REQUIRE_FALSE(withFps.alphaScaling.has_value());
        REQUIRE_FALSE(withFps.ispOutput);
    }
}

// | Build          | fps                 | enableUndistortion                     | alphaScaling, ispOutput |
// |----------------|---------------------|----------------------------------------|-------------------------|
// | NN capability  | from the capability | from the capability                    | from the capability     |
// | DN capability  | from the capability | from the capability                    | from the capability     |
// | SDN capability | from the capability | the capability value; true if not set  | from the capability     |
TEST_CASE("Camera capability build: fields come from the capability, SpatialDetectionNetwork sets undistortion when it is not set") {
    dai::Pipeline pipeline;
    const auto& model = deviceModel(pipeline);
    const auto archive = quasiArchive(model, std::nullopt);
    auto camera = pipeline.create<dai::node::Camera>()->build();

    for(auto node : nodesFor(model.platform)) {
        for(const std::optional<bool> undistortion : {std::optional<bool>(), std::optional<bool>(false), std::optional<bool>(true)}) {
            INFO(nodeName(node) << ": capability enableUndistortion " << (undistortion.has_value() ? (*undistortion ? "true" : "false") : "not set"));
            dai::ImgFrameCapability capability;
            capability.fps.fixed(10.0f);
            capability.alphaScaling = 0.5f;
            capability.ispOutput = true;
            capability.enableUndistortion = undistortion;
            // The build replaces size and type with the archive values
            capability.size.fixed(std::make_pair(640u, 480u));
            capability.type = dai::ImgFrame::Type::NV12;

            const auto request = buildWithCapability(pipeline, camera, node, archive, capability);
            REQUIRE(request.fps.value.has_value());
            REQUIRE(std::get<float>(*request.fps.value) == 10.0f);
            REQUIRE(request.alphaScaling == std::optional<float>(0.5f));
            REQUIRE(request.ispOutput);
            if(node == NodeType::SPATIAL_DETECTION_NETWORK && !undistortion.has_value()) {
                REQUIRE(request.enableUndistortion == std::optional<bool>(true));
            } else {
                REQUIRE(request.enableUndistortion == undistortion);
            }
            requireArchiveSizeAndType(request, model);
        }
    }
}

// | Condition                                             | Result                                                       |
// |-------------------------------------------------------|--------------------------------------------------------------|
// | Archive resize_mode is not CROP, STRETCH or LETTERBOX | The archive does not load: Invalid preprocessing resize_mode |
TEST_CASE("NNArchive does not load an archive with an unsupported resize_mode") {
    REQUIRE_THROWS_WITH(nn_archive_test::loadQuasiArchive("quasi.dlc", "FOO"), ContainsSubstring("Invalid preprocessing resize_mode: FOO"));
}

// Decision matrix: errors
// | Condition                                                        | Result                                                                        |
// |------------------------------------------------------------------|-------------------------------------------------------------------------------|
// | A program changes the loaded config to a value that is not valid | getInputResizeMode throws Unsupported preprocessing resize_mode in NNArchive  |
TEST_CASE("NNArchive getInputResizeMode rejects an unsupported resize_mode in the loaded config") {
    auto archive = nn_archive_test::loadQuasiArchive("quasi.dlc", "CROP");
    REQUIRE(archive.getInputResizeMode() == dai::ImgResizeMode::CROP);

    // The config parser rejects unsupported values at load, so change the loaded config to reach this check
    auto& config = const_cast<dai::nn_archive::v1::Config&>(archive.getConfig<dai::nn_archive::v1::Config>());
    config.model.inputs[0].preprocessing.resizeMode = "FOO";
    REQUIRE_THROWS_WITH(archive.getInputResizeMode(), ContainsSubstring("Unsupported preprocessing resize_mode in NNArchive: FOO"));
}

// Decision matrix: errors
// | Condition                                       | Result                                             |
// |-------------------------------------------------|----------------------------------------------------|
// | The archive platform is not the device platform | Platform not supported by the neural network model |
TEST_CASE("Camera builds reject an archive that does not support the device platform") {
    dai::Pipeline pipeline;
    auto device = pipeline.getDefaultDevice();
    REQUIRE(device != nullptr);
    auto camera = pipeline.create<dai::node::Camera>()->build();

    // OTHER model types (for example ONNX) are not supported on any device platform, and each quasi model only on its own
    std::vector<std::pair<std::string, dai::NNArchive>> archives;
    archives.emplace_back("quasi.onnx", nn_archive_test::loadQuasiArchive("quasi.onnx", std::nullopt));
    for(const auto& model : QUASI_MODELS) {
        if(model.platform != device->getPlatform()) archives.emplace_back(model.file, quasiArchive(model, std::nullopt));
    }
    for(const auto& [file, archive] : archives) {
        const auto supported = archive.getSupportedPlatforms();
        const auto expected = "model supports [" + (supported.empty() ? std::string() : dai::platform2string(supported.front())) + "], device is "
                              + device->getPlatformAsString();
        for(auto node : nodesFor(device->getPlatform())) {
            INFO(nodeName(node) << ": " << file);
            REQUIRE_THROWS_WITH(buildWithFps(pipeline, camera, node, archive, std::nullopt, std::nullopt), ContainsSubstring(expected));
            REQUIRE_THROWS_WITH(buildWithCapability(pipeline, camera, node, archive, dai::ImgFrameCapability()), ContainsSubstring(expected));
        }
    }
}

TEST_CASE("Unsupported spatial stereo builds leave the camera unchanged") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC2NG) SKIP("RVC2NG only");
    auto camera = pipeline.create<dai::node::Camera>()->build();
    const auto requests = camera->properties.outputRequests.size();
    const auto archive = quasiArchive(deviceModel(pipeline), std::nullopt);
    constexpr auto SPATIAL = NodeType::SPATIAL_DETECTION_NETWORK;
    const auto error = ContainsSubstring("SpatialDetectionNetwork with StereoDepth is not supported on RVC2NG");
    REQUIRE_THROWS_WITH(buildWithFps(pipeline, camera, SPATIAL, archive, std::nullopt, std::nullopt), error);
    REQUIRE(camera->properties.outputRequests.size() == requests);
    REQUIRE_THROWS_WITH(buildWithCapability(pipeline, camera, SPATIAL, archive, dai::ImgFrameCapability()), error);
    REQUIRE(camera->properties.outputRequests.size() == requests);
}
