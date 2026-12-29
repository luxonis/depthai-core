#include <algorithm>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <thread>
#include <tuple>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"

// The PointCloud node runs on an RVC4 device, once on the CPU and once on the GPU (OpenCL). Both get the same
// synthetic depth (and color) frames through input queues; the GPU cloud has to equal the CPU cloud. On a device
// without a GPU the GPU node falls back to the CPU and the comparison still has to hold.

namespace {

constexpr unsigned W = 640, H = 400;
constexpr float FX = 500.f, FY = 500.f, CX = 320.f, CY = 200.f;
constexpr auto OUTPUT_TIMEOUT = std::chrono::seconds(10);

std::shared_ptr<dai::ImgFrame> makeDepthFrame(const dai::ImgTransformation& transformation, std::chrono::steady_clock::time_point timestamp, unsigned seed) {
    auto frame = std::make_shared<dai::ImgFrame>();
    const auto [width, height] = transformation.getSize();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depth(width * height);
    for(size_t i = 0; i < depth.size(); ++i) {
        // Mix of invalid pixels and a smooth depth ramp
        depth[i] = (i % 7 == 0) ? 0 : static_cast<uint16_t>(600 + ((i * 13 + seed * 101) % 2400));
    }
    std::vector<uint8_t> bytes(depth.size() * sizeof(uint16_t));
    std::memcpy(bytes.data(), depth.data(), bytes.size());
    frame->setData(std::move(bytes));
    frame->setTransformation(transformation);
    frame->setTimestamp(timestamp);
    frame->setSequenceNum(seed);
    return frame;
}

std::shared_ptr<dai::ImgFrame> makeColorFrame(const dai::ImgTransformation& transformation, std::chrono::steady_clock::time_point timestamp, unsigned seed) {
    auto frame = std::make_shared<dai::ImgFrame>();
    const auto [width, height] = transformation.getSize();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> data(width * height * 3);
    for(size_t i = 0; i < data.size(); ++i) data[i] = static_cast<uint8_t>((i * 31 + seed) % 251);
    frame->setData(std::move(data));
    frame->setTransformation(transformation);
    frame->setTimestamp(timestamp);
    frame->setSequenceNum(seed);
    return frame;
}

dai::ImgTransformation makeTransformation() {
    const std::array<std::array<float, 3>, 3> intrinsics = {{{FX, 0.f, CX}, {0.f, FY, CY}, {0.f, 0.f, 1.f}}};
    // Rotation around Z plus a translation: the extrinsics have to be applied exactly once, on the GPU or the CPU
    dai::Extrinsics extrinsics({{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}, {15.f, -25.f, 35.f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    // Mild radial distortion exercised through the ray table
    return dai::ImgTransformation(W, H, intrinsics, dai::CameraModel::Perspective, {0.05f, -0.01f}, extrinsics);
}

template <typename PointT>
void requireSamePoints(const std::vector<PointT>& gpu, const std::vector<PointT>& cpu) {
    REQUIRE(gpu.size() == cpu.size());
    REQUIRE_FALSE(gpu.empty());
    float worst = 0.f;
    for(size_t i = 0; i < cpu.size(); ++i) {
        worst = std::max({worst, std::abs(gpu[i].x - cpu[i].x), std::abs(gpu[i].y - cpu[i].y), std::abs(gpu[i].z - cpu[i].z)});
        if constexpr(std::is_same_v<PointT, dai::Point3fRGBA>) {
            REQUIRE(gpu[i].r == cpu[i].r);
            REQUIRE(gpu[i].g == cpu[i].g);
            REQUIRE(gpu[i].b == cpu[i].b);
        }
    }
    INFO("largest coordinate difference GPU vs CPU: " << worst << " mm");
    REQUIRE(worst < 0.01f);  // float rounding only (values are up to 3000 mm)
}

/// Collects device log lines so that the test can tell whether the OpenCL backend was really used
struct DeviceLogCapture {
    std::mutex mutex;
    std::vector<std::string> lines;

    explicit DeviceLogCapture(dai::Device& device) {
        device.setLogLevel(dai::LogLevel::INFO);
        device.addLogCallback([this](dai::LogMessage message) {
            std::lock_guard<std::mutex> lock(mutex);
            lines.push_back(message.payload);
        });
    }

    bool contains(const std::string& needle) {
        std::lock_guard<std::mutex> lock(mutex);
        return std::any_of(lines.begin(), lines.end(), [&](const std::string& line) { return line.find(needle) != std::string::npos; });
    }
};

constexpr const char* GPU_READY_LOG = "PointCloud GPU backend ready";
constexpr const char* GPU_FALLBACK_LOG = "falling back to CPU";
constexpr const char* GPU_VOXELS_LOG = "PointCloud GPU backend computes voxels";
constexpr const char* GPU_FAILED_LOG = "computing on the CPU from now on";

/// On a device with a GPU the OpenCL backend has to be the one computing; without one the fallback has to be reported
void requireGpuPathAsExpected(dai::Device& device, DeviceLogCapture& logs) {
    // Device logs arrive asynchronously, give them a moment
    for(int i = 0; i < 50 && !logs.contains(GPU_READY_LOG) && !logs.contains(GPU_FALLBACK_LOG); ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if(device.hasGPU()) {
        REQUIRE(logs.contains(GPU_READY_LOG));
        REQUIRE_FALSE(logs.contains(GPU_FALLBACK_LOG));
    } else {
        REQUIRE(logs.contains(GPU_FALLBACK_LOG));
    }
}

struct TwoNodes {
    dai::Pipeline pipeline;
    std::shared_ptr<dai::node::PointCloud> cpu;
    std::shared_ptr<dai::node::PointCloud> gpu;
    std::shared_ptr<dai::InputQueue> cpuDepth, gpuDepth, cpuColor, gpuColor;
    std::shared_ptr<dai::MessageQueue> cpuOut, gpuOut;
    std::unique_ptr<DeviceLogCapture> logs;

    explicit TwoNodes(bool organized, bool color) {
        if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC4) {
            logs = std::make_unique<DeviceLogCapture>(*pipeline.getDefaultDevice());
        }
        auto make = [&](bool useGpu) {
            auto node = pipeline.create<dai::node::PointCloud>();
            node->setRunOnHost(false);
            node->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);
            node->initialConfig->setOrganized(organized);
            node->setBackend(useGpu ? dai::Backend::GPU : dai::Backend::CPU).setNumThreads(2);
            return node;
        };
        cpu = make(false);
        gpu = make(true);
        cpuDepth = cpu->inputDepth.createInputQueue();
        gpuDepth = gpu->inputDepth.createInputQueue();
        if(color) {
            cpuColor = cpu->getColorInput().createInputQueue();
            gpuColor = gpu->getColorInput().createInputQueue();
        }
        cpuOut = cpu->outputPointCloud.createOutputQueue(4, false);
        gpuOut = gpu->outputPointCloud.createOutputQueue(4, false);
    }

    std::pair<std::shared_ptr<dai::PointCloudData>, std::shared_ptr<dai::PointCloudData>> sendAndReceive(
        unsigned seed, bool color, const dai::ImgTransformation& transformation = makeTransformation()) {
        const auto now = std::chrono::steady_clock::now();
        auto depth = makeDepthFrame(transformation, now, seed);
        cpuDepth->send(depth);
        gpuDepth->send(depth);
        if(color) {
            auto colorFrame = makeColorFrame(transformation, now, seed);
            cpuColor->send(colorFrame);
            gpuColor->send(colorFrame);
        }
        return receive();
    }

    std::pair<std::shared_ptr<dai::PointCloudData>, std::shared_ptr<dai::PointCloudData>> sendAndReceive(const std::shared_ptr<dai::ImgFrame>& depth) {
        cpuDepth->send(depth);
        gpuDepth->send(depth);
        return receive();
    }

    std::pair<std::shared_ptr<dai::PointCloudData>, std::shared_ptr<dai::PointCloudData>> receive() {
        bool timedOut = false;
        auto cpuCloud = cpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
        REQUIRE_FALSE(timedOut);
        auto gpuCloud = gpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(cpuCloud != nullptr);
        REQUIRE(gpuCloud != nullptr);
        return {gpuCloud, cpuCloud};
    }
};

bool skipUnlessRvc4(dai::Pipeline& pipeline) {
    if(pipeline.getDefaultDevice()->getPlatform() != dai::Platform::RVC4) {
        WARN("Skipping: the on-device PointCloud GPU path exists on RVC4 only");
        return true;
    }
    if(!pipeline.getDefaultDevice()->hasGPU()) {
        WARN("Device reports no GPU: the GPU node has to fall back to the CPU, the comparison still holds");
    }
    return false;
}

/// The voxel kernels have to be the ones computing, not the dense GPU path followed by the CPU grid
void requireGpuVoxels(TwoNodes& nodes) {
    auto& device = *nodes.pipeline.getDefaultDevice();
    requireGpuPathAsExpected(device, *nodes.logs);
    if(!device.hasGPU()) return;
    for(int i = 0; i < 50 && !nodes.logs->contains(GPU_VOXELS_LOG); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    REQUIRE(nodes.logs->contains(GPU_VOXELS_LOG));
    REQUIRE_FALSE(nodes.logs->contains(GPU_FAILED_LOG));
}

}  // namespace

TEST_CASE("On-device GPU point cloud equals the CPU point cloud", "[PointCloud][GPU]") {
    const bool organized = GENERATE(false, true);
    TwoNodes nodes(organized, false);
    if(skipUnlessRvc4(nodes.pipeline)) return;
    nodes.pipeline.start();

    for(unsigned seed = 0; seed < 5; ++seed) {
        auto [gpuCloud, cpuCloud] = nodes.sendAndReceive(seed, false);
        REQUIRE(gpuCloud->isOrganized() == organized);
        REQUIRE(gpuCloud->getWidth() == cpuCloud->getWidth());
        REQUIRE(gpuCloud->getHeight() == cpuCloud->getHeight());
        if(organized) {
            REQUIRE(cpuCloud->getPoints().size() == W * H);
        } else {
            REQUIRE(cpuCloud->getPoints().size() == W * H - (W * H + 6) / 7);
        }
        requireSamePoints(gpuCloud->getPoints(), cpuCloud->getPoints());
    }
    requireGpuPathAsExpected(*nodes.pipeline.getDefaultDevice(), *nodes.logs);
    nodes.pipeline.stop();
}

TEST_CASE("On-device GPU colored point cloud equals the CPU point cloud", "[PointCloud][GPU][Colored]") {
    TwoNodes nodes(false, true);
    if(skipUnlessRvc4(nodes.pipeline)) return;
    nodes.pipeline.start();

    for(unsigned seed = 0; seed < 3; ++seed) {
        auto [gpuCloud, cpuCloud] = nodes.sendAndReceive(seed, true);
        REQUIRE(cpuCloud->isColor());
        REQUIRE(gpuCloud->isColor());
        requireSamePoints(gpuCloud->getPointsRGB(), cpuCloud->getPointsRGB());
    }
    requireGpuPathAsExpected(*nodes.pipeline.getDefaultDevice(), *nodes.logs);
    nodes.pipeline.stop();
}

TEST_CASE("On-device voxel centroids and colors agree across backends", "[PointCloud][GPU][Voxel]") {
    const auto scale = GENERATE(1u, 2u);
    CAPTURE(scale);
    TwoNodes nodes(false, true);
    if(skipUnlessRvc4(nodes.pipeline)) return;
    for(auto& node : {nodes.cpu, nodes.gpu}) node->initialConfig->setMinDistance(1024).setMaxDistance(2048).setVoxelSize(64);
    const std::array<std::array<float, 3>, 3> intrinsics = {{{512.f * scale, 0, CX * scale}, {0, 512.f * scale, CY * scale}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation frame(W * scale, H * scale, intrinsics, dai::CameraModel::Perspective, {}, extrinsics);
    nodes.pipeline.start();
    for(unsigned seed = 0; seed < 3; ++seed) {
        auto [gpuCloud, cpuCloud] = nodes.sendAndReceive(seed, true, frame);
        auto gpu = gpuCloud->getPointsRGB();
        auto cpu = cpuCloud->getPointsRGB();
        REQUIRE(cpu.size() < W * H * scale * scale / 4);
        auto order = [](const auto& a, const auto& b) {
            auto key = [](const auto& p) { return std::make_tuple(std::floor(p.x / 64), std::floor(p.y / 64), std::floor(p.z / 64)); };
            return key(a) < key(b);
        };
        std::sort(gpu.begin(), gpu.end(), order);
        std::sort(cpu.begin(), cpu.end(), order);
        requireSamePoints(gpu, cpu);
        REQUIRE(cpuCloud->getMinZ() >= 1024);
        REQUIRE(cpuCloud->getMaxZ() <= 2048);
    }
    requireGpuVoxels(nodes);
    nodes.pipeline.stop();
}

TEST_CASE("On-device voxel centroid stays accurate when every pixel falls into one cell", "[PointCloud][GPU][Voxel]") {
    constexpr unsigned width = 1280, height = 800;
    TwoNodes nodes(false, false);
    if(skipUnlessRvc4(nodes.pipeline)) return;
    for(auto& node : {nodes.cpu, nodes.gpu}) node->initialConfig->setVoxelSize(4096);
    nodes.pipeline.start();
    const std::array<std::array<float, 3>, 3> intrinsics = {{{1000, 0, 0}, {0, 1000, 0}, {0, 0, 1}}};
    const dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depth(width * height, 1000);
    std::fill(depth.begin() + depth.size() / 2, depth.end(), 2000);
    frame->setData(std::vector<uint8_t>(reinterpret_cast<const uint8_t*>(depth.data()), reinterpret_cast<const uint8_t*>(depth.data() + depth.size())));
    frame->setTransformation(dai::ImgTransformation(width, height, intrinsics, dai::CameraModel::Perspective, {}, extrinsics));
    frame->setTimestamp(std::chrono::steady_clock::now());
    auto [gpuCloud, cpuCloud] = nodes.sendAndReceive(frame);
    const auto gpu = gpuCloud->getPoints();
    REQUIRE(gpu.size() == 1);
    REQUIRE(std::abs(gpu[0].z - 1500.f) < 0.01f);
    requireSamePoints(gpu, cpuCloud->getPoints());
    requireGpuVoxels(nodes);
    nodes.pipeline.stop();
}

TEST_CASE("On-device GPU point cloud handles output resize and repeated restarts cleanly", "[PointCloud][GPU]") {
    const std::array<std::array<float, 3>, 3> smallIntrinsics = {{{FX / 2.f, 0.f, CX / 2.f}, {0.f, FY / 2.f, CY / 2.f}, {0.f, 0.f, 1.f}}};
    const dai::Extrinsics extrinsics({{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}, {15.f, -25.f, 35.f}, dai::CameraBoardSocket::CAM_A, dai::LengthUnit::MILLIMETER);
    const dai::ImgTransformation smallTransformation(W / 2, H / 2, smallIntrinsics, dai::CameraModel::Perspective, {0.05f, -0.01f}, extrinsics);

    for(unsigned cycle = 0; cycle < 2; ++cycle) {
        CAPTURE(cycle);
        TwoNodes nodes(true, false);
        if(skipUnlessRvc4(nodes.pipeline)) return;
        nodes.pipeline.start();

        auto [gpuLarge, cpuLarge] = nodes.sendAndReceive(cycle * 10 + 1, false);
        REQUIRE(gpuLarge->getWidth() == W);
        REQUIRE(gpuLarge->getHeight() == H);
        requireSamePoints(gpuLarge->getPoints(), cpuLarge->getPoints());

        auto [gpuSmall, cpuSmall] = nodes.sendAndReceive(cycle * 10 + 2, false, smallTransformation);
        REQUIRE(gpuSmall->getWidth() == W / 2);
        REQUIRE(gpuSmall->getHeight() == H / 2);
        requireSamePoints(gpuSmall->getPoints(), cpuSmall->getPoints());

        requireGpuPathAsExpected(*nodes.pipeline.getDefaultDevice(), *nodes.logs);
        nodes.pipeline.stop();
        nodes.pipeline.wait();
        REQUIRE_FALSE(nodes.logs->contains(GPU_FAILED_LOG));
    }
}
