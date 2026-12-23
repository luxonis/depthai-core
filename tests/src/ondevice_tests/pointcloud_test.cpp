#include <array>
#include <catch2/catch_all.hpp>
#include <catch2/catch_test_macros.hpp>
#include <chrono>
#include <cstring>
#include <depthai/depthai.hpp>

#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"

constexpr auto WIDTH = 640;
constexpr auto HEIGHT = 400;
std::shared_ptr<dai::MessageQueue> configurePipeline(bool organized, dai::Pipeline& pipeline) {
    auto monoLeft = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto monoRight = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);
    auto stereo = pipeline.create<dai::node::StereoDepth>();
    auto pointcloud = pipeline.create<dai::node::PointCloud>();

    if(organized) {
        pointcloud->initialConfig->setOrganized(true);
    }

    monoLeft->requestOutput(std::make_pair(WIDTH, HEIGHT))->link(stereo->left);
    monoRight->requestOutput(std::make_pair(WIDTH, HEIGHT))->link(stereo->right);
    stereo->depth.link(pointcloud->inputDepth);
    return pointcloud->outputPointCloud.createOutputQueue();
}

TEST_CASE("organized pointcloud") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping organized pointcloud test: PointCloud node is not supported on RVC2.");
        return;
    }
    auto outQ = configurePipeline(true, pipeline);
    pipeline.start();
    for(int i = 0; i < 10; ++i) {
        auto pcl = outQ->get<dai::PointCloudData>();
        REQUIRE(pcl != nullptr);
        REQUIRE(pcl->getWidth() == WIDTH);
        REQUIRE(pcl->getHeight() == HEIGHT);
        REQUIRE(pcl->getPoints().size() == WIDTH * HEIGHT);
        REQUIRE(pcl->getMinX() <= pcl->getMaxX());
        REQUIRE(pcl->getMinY() <= pcl->getMaxY());
        REQUIRE(pcl->getMinZ() <= pcl->getMaxZ());
    }
}

TEST_CASE("sparse pointcloud") {
    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping sparse pointcloud test: PointCloud node is not supported on RVC2.");
        return;
    }
    auto outQ = configurePipeline(false, pipeline);
    pipeline.start();
    for(int i = 0; i < 10; ++i) {
        auto pcl = outQ->get<dai::PointCloudData>();
        REQUIRE(pcl != nullptr);
        REQUIRE(pcl->getHeight() == 1);
        REQUIRE(pcl->getWidth() == pcl->getPoints().size());
        REQUIRE(pcl->getPoints().size() <= WIDTH * HEIGHT);
        REQUIRE(pcl->getMinX() <= pcl->getMaxX());
        REQUIRE(pcl->getMinY() <= pcl->getMaxY());
        REQUIRE(pcl->getMinZ() <= pcl->getMaxZ());
    }
}

TEST_CASE("PointCloud compensates perspective distortion in depth rays") {
    const auto [useDevice, runOnHost] = GENERATE(table<bool, bool>({{false, true}, {true, true}, {true, false}}));
    CAPTURE(useDevice, runOnHost);
    dai::Pipeline pipeline(useDevice);
    if(!runOnHost && pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping device-side PointCloud on RVC2.");
        return;
    }

    auto pointcloud = pipeline.create<dai::node::PointCloud>();
    if(useDevice) {
        pointcloud->setRunOnHost(runOnHost);
    }
    pointcloud->initialConfig->setOrganized(true);
    pointcloud->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);

    auto depthInQ = pointcloud->inputDepth.createInputQueue();
    auto outQ = pointcloud->outputPointCloud.createOutputQueue(4, false);

    constexpr unsigned W = 5, H = 3;
    constexpr float FX = 100.f, FY = 100.f, CX = 2.f, CY = 1.f;
    constexpr unsigned CX_PIXEL = 2, CY_PIXEL = 1;
    constexpr float DEPTH_MM = 1000.f;
    constexpr float K1 = 100.f;
    constexpr float EXPECTED_UNDISTORTED_X_MM = 19.282993f;

    const std::array<std::array<float, 3>, 3> intrinsics = {{{FX, 0.f, CX}, {0.f, FY, CY}, {0.f, 0.f, 1.f}}};
    dai::Extrinsics extrinsics({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_B);
    dai::ImgTransformation transformation(W, H, intrinsics, dai::CameraModel::Perspective, {K1}, extrinsics);

    auto depthFrame = std::make_shared<dai::ImgFrame>();
    depthFrame->setWidth(W);
    depthFrame->setHeight(H);
    depthFrame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depthData(W * H, static_cast<uint16_t>(DEPTH_MM));
    std::vector<uint8_t> depthBytes(depthData.size() * sizeof(uint16_t));
    std::memcpy(depthBytes.data(), depthData.data(), depthBytes.size());
    depthFrame->setData(std::move(depthBytes));
    depthFrame->setTransformation(transformation);

    pipeline.start();
    REQUIRE(pointcloud->runOnHost() == runOnHost);
    REQUIRE(pointcloud->sync->runOnHost() == runOnHost);
    depthInQ->send(depthFrame);

    bool timedOut = false;
    auto pointCloudData = outQ->get<dai::PointCloudData>(std::chrono::seconds(5), timedOut);
    REQUIRE_FALSE(timedOut);
    REQUIRE(pointCloudData != nullptr);
    REQUIRE(pointCloudData->isOrganized());

    const auto points = pointCloudData->getPoints();
    REQUIRE(points.size() == W * H);

    // The centre pixel has no radial distortion and lies on the optical axis.
    const auto& centre = points[CY_PIXEL * W + CX_PIXEL];
    REQUIRE(centre.x == Catch::Approx(0.f));
    REQUIRE(centre.y == Catch::Approx(0.f));
    REQUIRE(centre.z == Catch::Approx(DEPTH_MM));

    // At (u=4,v=1), xd=(u-cx)/fx=0.02. With k1=100, the undistorted
    // normalized ray is 0.019282993, giving x=19.282993 mm at z=1000 mm.
    const auto& right = points[1 * W + 4];
    REQUIRE(right.x == Catch::Approx(EXPECTED_UNDISTORTED_X_MM).epsilon(0.0001f));
    REQUIRE(right.y == Catch::Approx(0.f));
    REQUIRE(right.z == Catch::Approx(DEPTH_MM));

    // Radial distortion is symmetric around the principal point.
    const auto& left = points[1 * W + 0];
    REQUIRE(left.x == Catch::Approx(-EXPECTED_UNDISTORTED_X_MM).epsilon(0.0001f));
    REQUIRE(left.y == Catch::Approx(0.f));
    REQUIRE(left.z == Catch::Approx(DEPTH_MM));

    pipeline.stop();
}

// ============================================================================
// Colorization proceeds with mismatched extrinsics (warning logged, no skip)
// ============================================================================
TEST_CASE("Colorization proceeds despite mismatched frame extrinsics") {
    // This test verifies that when depth and color frames have different
    // toCameraSocket extrinsics, the PointCloud node still produces a
    // colorized point cloud (with a warning log) rather than falling back to
    // depth-only output.

    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping mismatched extrinsics test: PointCloud node is not supported on RVC2.");
        return;
    }

    auto pc = pipeline.create<dai::node::PointCloud>();
    pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);

    auto depthInQ = pc->inputDepth.createInputQueue();
    auto colorInQ = pc->getColorInput().createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);

    pipeline.start();

    constexpr unsigned W = 4, H = 4;
    std::array<std::array<float, 3>, 3> intrinsics = {{{100.f, 0.f, 2.f}, {0.f, 100.f, 2.f}, {0.f, 0.f, 1.f}}};

    // Depth extrinsics → CAM_B
    dai::Extrinsics depthExt({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_B);
    dai::ImgTransformation depthTransform(W, H, intrinsics, dai::CameraModel::Perspective, {}, depthExt);

    // Color extrinsics → CAM_A (mismatched!)
    dai::Extrinsics colorExt({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_A);
    dai::ImgTransformation colorTransform(W, H, intrinsics, dai::CameraModel::Perspective, {}, colorExt);

    // Create synthetic depth frame (RAW16)
    auto depthFrame = std::make_shared<dai::ImgFrame>();
    depthFrame->setWidth(W);
    depthFrame->setHeight(H);
    depthFrame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depthData(W * H, 1000);
    std::vector<uint8_t> depthBytes(depthData.size() * sizeof(uint16_t));
    std::memcpy(depthBytes.data(), depthData.data(), depthBytes.size());
    depthFrame->setData(std::move(depthBytes));
    depthFrame->setTransformation(depthTransform);

    // Create synthetic color frame (RGB888i) — same size
    auto colorFrame = std::make_shared<dai::ImgFrame>();
    colorFrame->setWidth(W);
    colorFrame->setHeight(H);
    colorFrame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> colorData(W * H * 3, 0);
    for(unsigned i = 0; i < W * H; ++i) {
        colorData[i * 3 + 0] = 100;  // R
        colorData[i * 3 + 1] = 150;  // G
        colorData[i * 3 + 2] = 200;  // B
    }
    colorFrame->setData(std::move(colorData));
    colorFrame->setTransformation(colorTransform);

    // Send frames
    depthInQ->send(depthFrame);
    colorInQ->send(colorFrame);

    // Get output — should be colorized despite extrinsics mismatch
    auto pcd = outQ->get<dai::PointCloudData>();
    REQUIRE(pcd != nullptr);
    REQUIRE(pcd->isColor());
    REQUIRE(pcd->getWidth() > 0);

    // Verify color data is present
    auto points = pcd->getPointsRGB();
    REQUIRE(!points.empty());
    for(const auto& p : points) {
        if(p.z > 0.f) {
            REQUIRE(p.r == 100);
            REQUIRE(p.g == 150);
            REQUIRE(p.b == 200);
        }
    }

    pipeline.stop();
}

// ============================================================================
// Colorization proceeds with mismatched intrinsics (warning logged, no skip)
// ============================================================================
TEST_CASE("Colorization proceeds despite mismatched frame intrinsics") {
    // This test verifies that when depth and color frames have different
    // intrinsic matrices, the PointCloud node still produces a colorized
    // point cloud (with a warning log) rather than falling back to depth-only.

    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping mismatched intrinsics test: PointCloud node is not supported on RVC2.");
        return;
    }

    auto pc = pipeline.create<dai::node::PointCloud>();
    pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);

    auto depthInQ = pc->inputDepth.createInputQueue();
    auto colorInQ = pc->getColorInput().createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);

    pipeline.start();

    constexpr unsigned W = 4, H = 4;

    // Different intrinsics for depth and color
    std::array<std::array<float, 3>, 3> depthIntrinsics = {{{100.f, 0.f, 2.f}, {0.f, 100.f, 2.f}, {0.f, 0.f, 1.f}}};
    std::array<std::array<float, 3>, 3> colorIntrinsics = {{{200.f, 0.f, 3.f}, {0.f, 200.f, 3.f}, {0.f, 0.f, 1.f}}};

    dai::Extrinsics ext({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_B);
    dai::ImgTransformation depthTransform(W, H, depthIntrinsics, dai::CameraModel::Perspective, {}, ext);
    dai::ImgTransformation colorTransform(W, H, colorIntrinsics, dai::CameraModel::Perspective, {}, ext);

    // Create synthetic depth frame (RAW16)
    auto depthFrame = std::make_shared<dai::ImgFrame>();
    depthFrame->setWidth(W);
    depthFrame->setHeight(H);
    depthFrame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depthData(W * H, 1000);
    std::vector<uint8_t> depthBytes(depthData.size() * sizeof(uint16_t));
    std::memcpy(depthBytes.data(), depthData.data(), depthBytes.size());
    depthFrame->setData(std::move(depthBytes));
    depthFrame->setTransformation(depthTransform);

    // Create synthetic color frame (RGB888i)
    auto colorFrame = std::make_shared<dai::ImgFrame>();
    colorFrame->setWidth(W);
    colorFrame->setHeight(H);
    colorFrame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> colorData(W * H * 3, 0);
    for(unsigned i = 0; i < W * H; ++i) {
        colorData[i * 3 + 0] = 50;
        colorData[i * 3 + 1] = 100;
        colorData[i * 3 + 2] = 200;
    }
    colorFrame->setData(std::move(colorData));
    colorFrame->setTransformation(colorTransform);

    depthInQ->send(depthFrame);
    colorInQ->send(colorFrame);

    auto pcd = outQ->get<dai::PointCloudData>();
    REQUIRE(pcd != nullptr);
    REQUIRE(pcd->isColor());
    REQUIRE(pcd->getWidth() > 0);

    auto points = pcd->getPointsRGB();
    REQUIRE(!points.empty());
    for(const auto& p : points) {
        if(p.z > 0.f) {
            REQUIRE(p.r == 50);
            REQUIRE(p.g == 100);
            REQUIRE(p.b == 200);
        }
    }

    pipeline.stop();
}

// ============================================================================
// Colorization proceeds with mismatched distortion (warning logged, no skip)
// ============================================================================
TEST_CASE("Colorization proceeds despite mismatched frame distortion") {
    // This test verifies that when depth and color frames have different
    // distortion models or coefficients, the PointCloud node still produces
    // a colorized point cloud (with a warning log) rather than falling back
    // to depth-only.

    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping mismatched distortion test: PointCloud node is not supported on RVC2.");
        return;
    }

    auto pc = pipeline.create<dai::node::PointCloud>();
    pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);

    auto depthInQ = pc->inputDepth.createInputQueue();
    auto colorInQ = pc->getColorInput().createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);

    pipeline.start();

    constexpr unsigned W = 4, H = 4;
    std::array<std::array<float, 3>, 3> intrinsics = {{{100.f, 0.f, 2.f}, {0.f, 100.f, 2.f}, {0.f, 0.f, 1.f}}};

    dai::Extrinsics ext({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_B);

    // Different distortion: depth has no distortion, color has some coefficients
    dai::ImgTransformation depthTransform(W, H, intrinsics, dai::CameraModel::Perspective, {}, ext);
    dai::ImgTransformation colorTransform(W, H, intrinsics, dai::CameraModel::Fisheye, {0.1f, -0.2f, 0.0f, 0.0f, 0.05f}, ext);

    // Create synthetic depth frame (RAW16)
    auto depthFrame = std::make_shared<dai::ImgFrame>();
    depthFrame->setWidth(W);
    depthFrame->setHeight(H);
    depthFrame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depthData(W * H, 1000);
    std::vector<uint8_t> depthBytes(depthData.size() * sizeof(uint16_t));
    std::memcpy(depthBytes.data(), depthData.data(), depthBytes.size());
    depthFrame->setData(std::move(depthBytes));
    depthFrame->setTransformation(depthTransform);

    // Create synthetic color frame (RGB888i)
    auto colorFrame = std::make_shared<dai::ImgFrame>();
    colorFrame->setWidth(W);
    colorFrame->setHeight(H);
    colorFrame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> colorData(W * H * 3, 0);
    for(unsigned i = 0; i < W * H; ++i) {
        colorData[i * 3 + 0] = 80;
        colorData[i * 3 + 1] = 160;
        colorData[i * 3 + 2] = 240;
    }
    colorFrame->setData(std::move(colorData));
    colorFrame->setTransformation(colorTransform);

    depthInQ->send(depthFrame);
    colorInQ->send(colorFrame);

    auto pcd = outQ->get<dai::PointCloudData>();
    REQUIRE(pcd != nullptr);
    REQUIRE(pcd->isColor());
    REQUIRE(pcd->getWidth() > 0);

    auto points = pcd->getPointsRGB();
    REQUIRE(!points.empty());
    for(const auto& p : points) {
        if(p.z > 0.f) {
            REQUIRE(p.r == 80);
            REQUIRE(p.g == 160);
            REQUIRE(p.b == 240);
        }
    }

    pipeline.stop();
}

// ============================================================================
// Colorization proceeds with mismatched distortion coefficients (same model)
// ============================================================================
TEST_CASE("Colorization proceeds despite mismatched distortion coefficients") {
    // This test exercises the coefficient-comparison branch: same distortion
    // model on both frames but different coefficient values.

    dai::Pipeline pipeline;
    if(pipeline.getDefaultDevice()->getPlatform() == dai::Platform::RVC2) {
        WARN("Skipping mismatched distortion coefficients test: PointCloud node is not supported on RVC2.");
        return;
    }

    auto pc = pipeline.create<dai::node::PointCloud>();
    pc->initialConfig->setLengthUnit(dai::LengthUnit::MILLIMETER);

    auto depthInQ = pc->inputDepth.createInputQueue();
    auto colorInQ = pc->getColorInput().createInputQueue();
    auto outQ = pc->outputPointCloud.createOutputQueue(4, false);

    pipeline.start();

    constexpr unsigned W = 4, H = 4;
    std::array<std::array<float, 3>, 3> intrinsics = {{{100.f, 0.f, 2.f}, {0.f, 100.f, 2.f}, {0.f, 0.f, 1.f}}};

    dai::Extrinsics ext({{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, {0, 0, 0}, dai::CameraBoardSocket::CAM_B);

    // Same model (Fisheye) but different coefficients
    dai::ImgTransformation depthTransform(W, H, intrinsics, dai::CameraModel::Fisheye, {0.1f, -0.2f, 0.0f, 0.0f, 0.05f}, ext);
    dai::ImgTransformation colorTransform(W, H, intrinsics, dai::CameraModel::Fisheye, {0.3f, -0.1f, 0.01f, 0.0f, 0.02f}, ext);

    // Create synthetic depth frame (RAW16)
    auto depthFrame = std::make_shared<dai::ImgFrame>();
    depthFrame->setWidth(W);
    depthFrame->setHeight(H);
    depthFrame->setType(dai::ImgFrame::Type::RAW16);
    std::vector<uint16_t> depthData(W * H, 1000);
    std::vector<uint8_t> depthBytes(depthData.size() * sizeof(uint16_t));
    std::memcpy(depthBytes.data(), depthData.data(), depthBytes.size());
    depthFrame->setData(std::move(depthBytes));
    depthFrame->setTransformation(depthTransform);

    // Create synthetic color frame (RGB888i)
    auto colorFrame = std::make_shared<dai::ImgFrame>();
    colorFrame->setWidth(W);
    colorFrame->setHeight(H);
    colorFrame->setType(dai::ImgFrame::Type::RGB888i);
    std::vector<uint8_t> colorData(W * H * 3, 0);
    for(unsigned i = 0; i < W * H; ++i) {
        colorData[i * 3 + 0] = 70;
        colorData[i * 3 + 1] = 140;
        colorData[i * 3 + 2] = 210;
    }
    colorFrame->setData(std::move(colorData));
    colorFrame->setTransformation(colorTransform);

    depthInQ->send(depthFrame);
    colorInQ->send(colorFrame);

    auto pcd = outQ->get<dai::PointCloudData>();
    REQUIRE(pcd != nullptr);
    REQUIRE(pcd->isColor());
    REQUIRE(pcd->getWidth() > 0);

    auto points = pcd->getPointsRGB();
    REQUIRE(!points.empty());
    for(const auto& p : points) {
        if(p.z > 0.f) {
            REQUIRE(p.r == 70);
            REQUIRE(p.g == 140);
            REQUIRE(p.b == 210);
        }
    }

    pipeline.stop();
}
