#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/log/LogCallback.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/node/PointCloud.hpp"
#include "spdlog/logger.h"

namespace {

constexpr unsigned W = 8, H = 6;
constexpr float FX = 100.f, FY = 100.f, CX = 4.f, CY = 3.f;
constexpr uint16_t DEPTH_MM = 1000;
constexpr auto OUTPUT_TIMEOUT = std::chrono::seconds(5);

const std::array<std::array<float, 3>, 3> INTRINSICS = {{{FX, 0.f, CX}, {0.f, FY, CY}, {0.f, 0.f, 1.f}}};

dai::Extrinsics makeExtrinsics(float tx, float ty, float tz, dai::CameraBoardSocket toSocket, const std::string& toDeviceId) {
    dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {tx, ty, tz}, toSocket, dai::LengthUnit::MILLIMETER);
    extrinsics.toDeviceId = toDeviceId;
    return extrinsics;
}

std::shared_ptr<dai::ImgFrame> makeDepthFrame(
    const dai::Extrinsics& extrinsics, std::chrono::steady_clock::time_point timestamp, uint16_t depthMm = DEPTH_MM, unsigned width = W, unsigned height = H) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depth(width * height, depthMm);
    std::vector<uint8_t> bytes(depth.size() * sizeof(uint16_t));
    std::memcpy(bytes.data(), depth.data(), bytes.size());
    frame->setData(std::move(bytes));
    frame->setTransformation(dai::ImgTransformation(width, height, INTRINSICS, dai::CameraModel::Perspective, {}, extrinsics));
    frame->setTimestamp(timestamp);
    return frame;
}

std::shared_ptr<dai::ImgFrame> makeColorFrame(const dai::Extrinsics& extrinsics,
                                              std::chrono::steady_clock::time_point timestamp,
                                              uint8_t r,
                                              uint8_t g,
                                              uint8_t b,
                                              unsigned width = W,
                                              unsigned height = H) {
    auto frame = std::make_shared<dai::ImgFrame>();
    frame->setWidth(width);
    frame->setHeight(height);
    frame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> data(width * height * 3);
    for(unsigned i = 0; i < width * height; ++i) {
        data[i * 3 + 0] = r;
        data[i * 3 + 1] = g;
        data[i * 3 + 2] = b;
    }
    frame->setData(std::move(data));
    frame->setTransformation(dai::ImgTransformation(width, height, INTRINSICS, dai::CameraModel::Perspective, {}, extrinsics));
    frame->setTimestamp(timestamp);
    return frame;
}

dai::Point3f expectedLocalPoint(unsigned col, unsigned row, float depthMm = DEPTH_MM) {
    return {(static_cast<float>(col) - CX) / FX * depthMm, (static_cast<float>(row) - CY) / FY * depthMm, depthMm};
}

void requirePointsClose(const std::vector<dai::Point3f>& points, size_t offset, float dx, float dy, float dz, float depthMm = DEPTH_MM) {
    for(unsigned row = 0; row < H; ++row) {
        for(unsigned col = 0; col < W; ++col) {
            const auto expected = expectedLocalPoint(col, row, depthMm);
            const auto& p = points[offset + row * W + col];
            REQUIRE(p.x == Catch::Approx(expected.x + dx).margin(1e-3f));
            REQUIRE(p.y == Catch::Approx(expected.y + dy).margin(1e-3f));
            REQUIRE(p.z == Catch::Approx(expected.z + dz).margin(1e-3f));
        }
    }
}

struct HostPointCloudFixture {
    dai::Pipeline pipeline{false};
    std::shared_ptr<dai::node::PointCloud> pc;

    HostPointCloudFixture() {
        pc = pipeline.create<dai::node::PointCloud>();
        pc->setRunOnHost(true);
        pc->sync->setRunOnHost(true);
        pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);
    }

    ~HostPointCloudFixture() {
        if(pipeline.isRunning()) pipeline.stop();
    }

    std::shared_ptr<dai::PointCloudData> waitForOutput(dai::MessageQueue& queue) {
        bool timedOut = false;
        auto pcd = queue.get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
        REQUIRE_FALSE(timedOut);
        REQUIRE(pcd != nullptr);
        return pcd;
    }
};

}  // namespace

TEST_CASE_METHOD(HostPointCloudFixture, "A frame size that differs from its transformation is reported once", "[PointCloud][MultiStream]") {
    struct Counts {
        std::atomic<int> mismatched{0}, refused{0};
    };
    const auto counts = std::make_shared<Counts>();
    const int callback = dai::addLogCallback([counts](dai::LogMessage message) {
        if(message.payload.find("but its transformation is for") != std::string::npos) ++counts->mismatched;
        if(message.payload.find("unexpected depth frame") != std::string::npos) ++counts->refused;
    });
    pc->setLogLevel(dai::LogLevel::WARN);
    auto depthQ = pc->inputDepth.createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);
    pipeline.start();

    const auto extrinsics = makeExtrinsics(0.f, 0.f, 0.f, dai::CameraBoardSocket::CAM_A, "dev0");
    const auto makeFrame = [&](unsigned width, unsigned height, unsigned transformationWidth, unsigned transformationHeight) {
        const auto now = std::chrono::steady_clock::now();
        auto frame = makeDepthFrame(extrinsics, now, DEPTH_MM, width, height);
        frame->setTransformation(makeDepthFrame(extrinsics, now, DEPTH_MM, transformationWidth, transformationHeight)->transformation);
        return frame;
    };
    const auto refused = makeFrame(W, H, W, H);
    refused->setWidth(W + 1);
    const auto mismatchesAfter = [&](const std::shared_ptr<dai::ImgFrame>& frame) {
        const int refusedBefore = counts->refused;
        depthQ->send(frame);
        depthQ->send(refused);
        waitForOutput(*outQ);
        const auto deadline = std::chrono::steady_clock::now() + OUTPUT_TIMEOUT;
        while(counts->refused == refusedBefore && std::chrono::steady_clock::now() < deadline) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        REQUIRE(counts->refused == refusedBefore + 1);
        return counts->mismatched.load();
    };
    CHECK(mismatchesAfter(makeFrame(W, H, W, H)) == 0);
    CHECK(mismatchesAfter(makeFrame(W, H / 2, W, H / 2)) == 0);
    CHECK(mismatchesAfter(makeFrame(16, H, W, H)) == 0);     // Decimation pads the width to a multiple of 16
    CHECK(mismatchesAfter(makeFrame(W, H, W, H - 1)) == 0);  // and the height to a multiple of 2
    CHECK(mismatchesAfter(makeFrame(W + 1, H, W, H)) == 1);
    CHECK(mismatchesAfter(makeFrame(W, H, W, H)) == 1);
    CHECK(mismatchesAfter(makeFrame(W, H / 2, W, H)) == 1);
    pipeline.stop();
    dai::removeLogCallback(callback);
}

TEST_CASE_METHOD(HostPointCloudFixture, "Unlinked default depth and color inputs do not stall named streams", "[PointCloud][MultiStream]") {
    auto depthA = pc->getDepthInput("a").createInputQueue();
    auto depthB = pc->getDepthInput("b").createInputQueue();
    pc->getColorInput("a");
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);
    REQUIRE(pc->getDepthInputNames() == std::vector<std::string>{"", "a", "b"});
    pipeline.start();
    REQUIRE(pc->getDepthInputNames() == std::vector<std::string>{"", "a", "b"});
    REQUIRE(pc->syncInputs.has("color/a"));
    REQUIRE(pc->inputDepth.getName() == "depth");
    REQUIRE_FALSE(pc->inputDepth.isConnected());

    const auto now = std::chrono::steady_clock::now();
    const auto extrinsics = makeExtrinsics(0.f, 0.f, 0.f, dai::CameraBoardSocket::CAM_A, "dev0");
    depthA->send(makeDepthFrame(extrinsics, now));
    depthB->send(makeDepthFrame(extrinsics, now, 2000));

    auto pcd = waitForOutput(*outQ);
    auto points = pcd->getPoints();
    REQUIRE(points.size() == 2 * W * H);
    requirePointsClose(points, 0, 0.f, 0.f, 0.f, DEPTH_MM);
    requirePointsClose(points, W * H, 0.f, 0.f, 0.f, 2000.f);
}

namespace {

const std::vector<std::vector<float>> IDENTITY_ROTATION = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

dai::CalibrationHandler makeDeviceCalibration(const std::vector<float>& camBToCamAMm) {
    dai::CalibrationHandler handler;
    const std::vector<std::vector<float>> intrinsics = {{FX, 0.f, CX}, {0.f, FY, CY}, {0.f, 0.f, 1.f}};
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_A, intrinsics, W, H);
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, intrinsics, W, H);
    handler.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B,
                                dai::CameraBoardSocket::CAM_A,
                                IDENTITY_ROTATION,
                                {camBToCamAMm[0] / 10.f, camBToCamAMm[1] / 10.f, camBToCamAMm[2] / 10.f},
                                {camBToCamAMm[0] / 10.f, camBToCamAMm[1] / 10.f, camBToCamAMm[2] / 10.f});
    return handler;
}

}  // namespace

namespace {

static_assert(std::is_same_v<dai::node::PointCloudGpuBackend, dai::node::internal::PointCloudGpuBackend>);

struct FakeGpuBackend : dai::node::PointCloudGpuBackend {
    std::atomic<int> denseCalls{0};
    std::atomic<int> coloredCalls{0};
    std::atomic<int> memorySeen{0};
    std::atomic<int> transformsSeen{0};
    std::atomic<std::uint64_t> raysVersion{0};

    template <typename PointT>
    void deproject(const Geometry& g, const std::uint8_t* depthData, PointT* points) {
        for(size_t i = 0; i < static_cast<size_t>(g.width) * g.height; ++i) {
            uint16_t depth;
            std::memcpy(&depth, depthData + i * 2, 2);
            const float z = static_cast<float>(depth) * g.depthScale;
            float x = 0.f, y = 0.f;
            if(z > 0.f) {
                x = g.rays[i].x * z;
                y = g.rays[i].y * z;
            }
            points[i].x = x;
            points[i].y = y;
            points[i].z = z;
            if(g.hasTransform && z > 0.f) {
                const auto& T = g.transform;
                const float tx = T[0][0] * x + T[0][1] * y + T[0][2] * z + T[0][3];
                const float ty = T[1][0] * x + T[1][1] * y + T[1][2] * z + T[1][3];
                const float tz = T[2][0] * x + T[2][1] * y + T[2][2] * z + T[2][3];
                points[i].x = tx;
                points[i].y = ty;
                points[i].z = tz;
            }
        }
    }

    std::vector<dai::Point3f> dense;
    std::vector<dai::Point3fRGBA> denseColored;

    const dai::Point3f* computeDense(const Geometry& g, const std::uint8_t* depthData, const std::shared_ptr<dai::Memory>& depthMemory) override {
        ++denseCalls;
        if(depthMemory) ++memorySeen;
        if(g.hasTransform) ++transformsSeen;
        raysVersion = g.raysVersion;
        dense.resize(static_cast<size_t>(g.width) * g.height);
        deproject(g, depthData, dense.data());
        return dense.data();
    }

    const dai::Point3fRGBA* computeDenseColored(const Geometry& g,
                                                const std::uint8_t* depthData,
                                                const std::shared_ptr<dai::Memory>& depthMemory,
                                                const std::uint8_t* colorData,
                                                const std::shared_ptr<dai::Memory>& colorMemory) override {
        ++coloredCalls;
        if(depthMemory && colorMemory) ++memorySeen;
        denseColored.resize(static_cast<size_t>(g.width) * g.height);
        deproject(g, depthData, denseColored.data());
        for(size_t i = 0; i < denseColored.size(); ++i) {
            denseColored[i].r = colorData[i * 3];
            denseColored[i].g = colorData[i * 3 + 1];
            denseColored[i].b = colorData[i * 3 + 2];
            denseColored[i].a = 255;
        }
        return denseColored.data();
    }
};

struct FakeGpuPointCloud : dai::node::PointCloud {
    std::shared_ptr<FakeGpuBackend> backend;
    std::atomic<int> backendRequests{0};

   protected:
    std::shared_ptr<dai::node::PointCloudGpuBackend> createGpuBackend(uint32_t, std::shared_ptr<spdlog::logger>) override {
        ++backendRequests;
        return backend;
    }
};

template <typename NodeT>
std::shared_ptr<NodeT> createHostPointCloud(dai::Pipeline& pipeline) {
    auto node = std::shared_ptr<NodeT>(new NodeT());
    node->buildInternal();
    pipeline.add(node);
    node->setRunOnHost(true);
    node->sync->setRunOnHost(true);
    node->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);
    return node;
}

}  // namespace

TEST_CASE("A GPU backend computes the points and the transformation once", "[PointCloud][GPU]") {
    dai::Pipeline pipeline(false);
    auto cpu = createHostPointCloud<dai::node::PointCloud>(pipeline);
    auto gpu = createHostPointCloud<FakeGpuPointCloud>(pipeline);
    gpu->backend = std::make_shared<FakeGpuBackend>();
    gpu->useGPU(0);

    auto cpuDepth = cpu->inputDepth.createInputQueue();
    auto cpuColor = cpu->getColorInput().createInputQueue();
    auto gpuDepth = gpu->inputDepth.createInputQueue();
    auto gpuColor = gpu->getColorInput().createInputQueue();
    auto cpuOut = cpu->outputPointCloud.createOutputQueue(4, false);
    auto gpuOut = gpu->outputPointCloud.createOutputQueue(4, false);
    pipeline.start();

    const auto extrinsics = makeExtrinsics(10.f, -20.f, 30.f, dai::CameraBoardSocket::CAM_A, "dev0");
    const auto now = std::chrono::steady_clock::now();
    auto depth = makeDepthFrame(extrinsics, now, 1500);
    auto color = makeColorFrame(extrinsics, now, 1, 2, 3);
    cpuDepth->send(depth);
    cpuColor->send(color);
    gpuDepth->send(depth);
    gpuColor->send(color);

    bool timedOut = false;
    auto reference = cpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
    REQUIRE_FALSE(timedOut);
    auto result = gpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(gpu->backendRequests == 1);
    REQUIRE(gpu->backend->coloredCalls == 1);
    REQUIRE(gpu->backend->memorySeen == 1);
    REQUIRE(result->isColor());
    auto refPoints = reference->getPointsRGB();
    auto gpuPoints = result->getPointsRGB();
    REQUIRE(gpuPoints.size() == refPoints.size());
    REQUIRE(gpuPoints.size() == W * H);
    for(size_t i = 0; i < refPoints.size(); ++i) {
        REQUIRE(gpuPoints[i].x == Catch::Approx(refPoints[i].x).margin(1e-4f));
        REQUIRE(gpuPoints[i].y == Catch::Approx(refPoints[i].y).margin(1e-4f));
        REQUIRE(gpuPoints[i].z == Catch::Approx(refPoints[i].z).margin(1e-4f));
        REQUIRE(gpuPoints[i].r == refPoints[i].r);
        REQUIRE(gpuPoints[i].g == refPoints[i].g);
        REQUIRE(gpuPoints[i].b == refPoints[i].b);
    }
    requirePointsClose(reference->getPoints(), 0, 10.f, -20.f, 30.f, 1500.f);
    requirePointsClose(result->getPoints(), 0, 10.f, -20.f, 30.f, 1500.f);
    pipeline.stop();
}

TEST_CASE("A refused depth frame does not initialize its stream again", "[PointCloud][GPU]") {
    dai::Pipeline pipeline(false);
    auto pc = createHostPointCloud<FakeGpuPointCloud>(pipeline);
    pc->backend = std::make_shared<FakeGpuBackend>();
    pc->useGPU();
    auto depthQ = pc->inputDepth.createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);
    pipeline.start();

    const auto extrinsics = makeExtrinsics(0.f, 0.f, 0.f, dai::CameraBoardSocket::CAM_A, "dev0");
    const auto sendGood = [&]() {
        depthQ->send(makeDepthFrame(extrinsics, std::chrono::steady_clock::now()));
        bool timedOut = false;
        outQ->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
        REQUIRE_FALSE(timedOut);
        return pc->backend->raysVersion.load();
    };
    const auto raysVersion = sendGood();
    auto refused = makeDepthFrame(extrinsics, std::chrono::steady_clock::now());
    refused->setWidth(W + 1);
    depthQ->send(refused);
    REQUIRE(sendGood() == raysVersion);
    pipeline.stop();
}

TEST_CASE("GPU backend handles depth-only frames with distortion and a target socket", "[PointCloud][GPU]") {
    dai::Pipeline pipeline(false);
    auto cpu = createHostPointCloud<dai::node::PointCloud>(pipeline);
    auto gpu = createHostPointCloud<FakeGpuPointCloud>(pipeline);
    gpu->backend = std::make_shared<FakeGpuBackend>();
    for(dai::node::PointCloud* node : {cpu.get(), static_cast<dai::node::PointCloud*>(gpu.get())}) {
        node->setDeviceCalibration("dev0", makeDeviceCalibration({0.f, -100.f, 0.f}));
        node->setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_B);
    }
    gpu->useGPU();

    auto cpuDepth = cpu->inputDepth.createInputQueue();
    auto gpuDepth = gpu->inputDepth.createInputQueue();
    auto cpuOut = cpu->outputPointCloud.createOutputQueue(4, false);
    auto gpuOut = gpu->outputPointCloud.createOutputQueue(4, false);
    pipeline.start();

    const auto extrinsics = makeExtrinsics(0.f, 0.f, 0.f, dai::CameraBoardSocket::CAM_A, "dev0");
    auto frame = makeDepthFrame(extrinsics, std::chrono::steady_clock::now(), 0, 32, 24);
    {
        std::vector<uint16_t> depth(32 * 24);
        for(size_t k = 0; k < depth.size(); ++k) depth[k] = (k % 5 == 0) ? 0 : static_cast<uint16_t>(800 + k);
        std::vector<uint8_t> bytes(depth.size() * 2);
        std::memcpy(bytes.data(), depth.data(), bytes.size());
        frame->setData(std::move(bytes));
        frame->setTransformation(
            dai::ImgTransformation(32, 24, {{{FX, 0.f, 16.f}, {0.f, FY, 12.f}, {0.f, 0.f, 1.f}}}, dai::CameraModel::Perspective, {0.1f}, extrinsics));
    }
    cpuDepth->send(frame);
    gpuDepth->send(frame);

    bool timedOut = false;
    auto reference = cpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
    REQUIRE_FALSE(timedOut);
    auto result = gpuOut->get<dai::PointCloudData>(OUTPUT_TIMEOUT, timedOut);
    REQUIRE_FALSE(timedOut);
    auto refPoints = reference->getPoints();
    auto gpuPoints = result->getPoints();
    REQUIRE(gpu->backend->denseCalls == 1);
    REQUIRE(gpu->backend->transformsSeen == 1);
    REQUIRE(refPoints.size() == 32 * 24 - (32 * 24 + 4) / 5);
    REQUIRE(gpuPoints.size() == refPoints.size());
    for(size_t i = 0; i < refPoints.size(); ++i) {
        REQUIRE(gpuPoints[i].x == Catch::Approx(refPoints[i].x).margin(1e-3f));
        REQUIRE(gpuPoints[i].y == Catch::Approx(refPoints[i].y).margin(1e-3f));
        REQUIRE(gpuPoints[i].z == Catch::Approx(refPoints[i].z).margin(1e-3f));
    }
    pipeline.stop();
}

namespace {
struct InspectablePointCloud : dai::node::PointCloud {
    dai::PointCloudProperties& configuration() {
        return getProperties();
    }
};
}  // namespace

TEST_CASE("Backend setters update existing serialized properties without a second selector", "[PointCloud][Backend][Compat]") {
    using Method = dai::PointCloudProperties::ComputeMethod;
    dai::Pipeline pipeline(false);
    auto pc = createHostPointCloud<InspectablePointCloud>(pipeline);
    auto& props = pc->configuration();
    REQUIRE(props.computeMethod == Method::CPU);
    REQUIRE(props.numThreads == 2);
    REQUIRE(pc->getNumThreads() == 1);
    pc->setNumThreads(4).setBackend(dai::Backend::GPU);
    REQUIRE(props.computeMethod == Method::GPU);
    pc->setBackend(dai::Backend::CPU);
    REQUIRE(props.computeMethod == Method::CPU_MT);
    REQUIRE(props.numThreads == 4);
    REQUIRE_THROWS_AS(pc->setBackend(dai::Backend::HW), std::invalid_argument);
    REQUIRE(pc->getBackend() == dai::Backend::CPU);
    pc->setNumThreads(1);
    REQUIRE(props.computeMethod == Method::CPU);
    pc->setNumThreads(0);
    REQUIRE(props.numThreads == 1);
    REQUIRE(pc->getNumThreads() == 1);
    pc->setBackend(dai::Backend::AUTO);
    REQUIRE(props.computeMethod == Method::GPU);
    REQUIRE(pc->getBackend() == dai::Backend::GPU);
    pc->useCPU();
    REQUIRE(props.computeMethod == Method::CPU);
    pc->useCPUMT();
    REQUIRE(props.computeMethod == Method::CPU_MT);
    REQUIRE(props.numThreads == 2);
    pc->useGPU(2);
    REQUIRE(props.computeMethod == Method::GPU);
    REQUIRE(props.gpuDevice == 2);
}
