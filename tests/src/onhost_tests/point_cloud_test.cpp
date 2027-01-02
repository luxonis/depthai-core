#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/DepthUnit.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/datatype/PointCloudData.hpp"
#include "depthai/pipeline/node/PointCloud.hpp"

namespace {

std::vector<uint16_t> makeConstantDepth(unsigned int w, unsigned int h, uint16_t depthMm) {
    return std::vector<uint16_t>(w * h, depthMm);
}

std::vector<uint16_t> makeDepthWithHoles(unsigned int w, unsigned int h, uint16_t depthMm, unsigned int holeEveryN) {
    std::vector<uint16_t> img(w * h);
    for(unsigned int i = 0; i < w * h; ++i) {
        img[i] = (i % holeEveryN == 0) ? 0 : depthMm;
    }
    return img;
}

std::vector<uint16_t> makeDepthGradient(unsigned int w, unsigned int h, uint16_t minDepth, uint16_t maxDepth) {
    std::vector<uint16_t> img(w * h);
    for(unsigned int row = 0; row < h; ++row) {
        uint16_t d = (h <= 1) ? minDepth : static_cast<uint16_t>(minDepth + (maxDepth - minDepth) * row / (h - 1));
        for(unsigned int col = 0; col < w; ++col) {
            img[row * w + col] = d;
        }
    }
    return img;
}

const uint8_t* asBytes(const std::vector<uint16_t>& v) {
    return reinterpret_cast<const uint8_t*>(v.data());
}

std::vector<std::vector<float>> eye3() {
    return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
}

std::vector<std::vector<float>> rot90y() {
    return {{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}};
}

std::vector<std::vector<float>> defaultIntrinsics() {
    return {{500.f, 0.f, 320.f}, {0.f, 500.f, 240.f}, {0.f, 0.f, 1.f}};
}

dai::CalibrationHandler makeTwoCameraHandler(const std::vector<std::vector<float>>& rotation,
                                             const std::vector<float>& translationCm,
                                             const std::vector<float>& specTranslationCm = {0, 0, 0}) {
    dai::CalibrationHandler handler;
    auto intr = defaultIntrinsics();
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_B, intr, 640, 480);
    handler.setCameraIntrinsics(dai::CameraBoardSocket::CAM_C, intr, 640, 480);
    handler.setCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, rotation, translationCm, specTranslationCm);
    return handler;
}

}  // namespace

TEST_CASE("Camera-to-camera 90-deg Y rotation with translation", "[PointCloud][CalibrationHandler][CameraExtrinsics]") {
    auto handler = makeTwoCameraHandler(rot90y(), {0.f, 0.f, 10.f});

    auto mat = handler.getCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, false, dai::LengthUnit::MILLIMETER);

    REQUIRE(mat[0][0] == Catch::Approx(0.f).margin(1e-6));
    REQUIRE(mat[0][2] == Catch::Approx(1.f));
    REQUIRE(mat[2][0] == Catch::Approx(-1.f));
    REQUIRE(mat[0][3] == Catch::Approx(0.f).margin(1e-4));
    REQUIRE(mat[2][3] == Catch::Approx(100.f));

    dai::node::PointCloud::Impl impl;
    impl.setExtrinsics(mat);
    std::vector<dai::Point3f> pts = {{0.f, 0.f, 1000.f}};
    impl.applyTransformation(pts);

    REQUIRE(pts[0].x == Catch::Approx(1000.f));
    REQUIRE(pts[0].y == Catch::Approx(0.f));
    REQUIRE(pts[0].z == Catch::Approx(100.f));
}

namespace {

std::vector<uint8_t> makeGradientColor(unsigned int w, unsigned int h) {
    std::vector<uint8_t> img(w * h * 3);
    for(unsigned int i = 0; i < w * h; ++i) {
        img[i * 3 + 0] = static_cast<uint8_t>(i % 256);
        img[i * 3 + 1] = static_cast<uint8_t>((i * 3) % 256);
        img[i * 3 + 2] = static_cast<uint8_t>((i * 7) % 256);
    }
    return img;
}

std::vector<dai::Point3fRGBA> computeDenseColored(dai::node::PointCloud::Impl& impl,
                                                  const std::vector<uint16_t>& depthImg,
                                                  const std::vector<uint8_t>& colorImg) {
    std::vector<dai::Point3fRGBA> pts;
    impl.computePointCloudDenseColored(asBytes(depthImg), colorImg.data(), pts);
    return pts;
}

}  // namespace

TEST_CASE("Colored filterValidPoints keeps only z > 0", "[PointCloud][Impl][Colored][Filter]") {
    dai::node::PointCloud::Impl impl;
    constexpr unsigned W = 8, H = 8;
    impl.setIntrinsics(200.f, 200.f, 4.f, 4.f, W, H);

    auto depth = makeDepthWithHoles(W, H, 2000, 4);
    auto color = makeGradientColor(W, H);
    auto dense = computeDenseColored(impl, depth, color);

    auto sparse = impl.filterValidPoints(dense);

    for(const auto& p : sparse) {
        REQUIRE(p.z > 0.f);
    }

    size_t expectedHoles = 0;
    for(unsigned int i = 0; i < W * H; ++i) {
        if(i % 4 == 0) expectedHoles++;
    }
    REQUIRE(sparse.size() == W * H - expectedHoles);

    size_t sparseIdx = 0;
    for(size_t i = 0; i < dense.size(); ++i) {
        if(dense[i].z > 0.f) {
            REQUIRE(sparse[sparseIdx].r == dense[i].r);
            REQUIRE(sparse[sparseIdx].g == dense[i].g);
            REQUIRE(sparse[sparseIdx].b == dense[i].b);
            sparseIdx++;
        }
    }
}

TEST_CASE("updateBoundingBox finds the smallest and largest coordinate at every position", "[PointCloud][PointCloudData]") {
    const size_t count = GENERATE(1u, 3u, 7u, 8u, 9u, 15u, 16u, 17u, 29u);
    const dai::Point3f low{-5.f, -6.f, -7.f}, high{5.f, 6.f, 7.f};
    for(size_t position = 0; position < count; ++position) {
        for(const auto& extreme : {low, high}) {
            std::vector<dai::Point3f> points(count, {1.f, 2.f, 3.f});
            points[position] = extreme;
            dai::PointCloudData pcd;
            pcd.setPoints(points);
            pcd.updateBoundingBox();
            const dai::Point3f other = count == 1 ? extreme : dai::Point3f{1.f, 2.f, 3.f};
            CAPTURE(count, position, extreme.x);
            REQUIRE(pcd.getMinX() == std::min(extreme.x, other.x));
            REQUIRE(pcd.getMinY() == std::min(extreme.y, other.y));
            REQUIRE(pcd.getMinZ() == std::min(extreme.z, other.z));
            REQUIRE(pcd.getMaxX() == std::max(extreme.x, other.x));
            REQUIRE(pcd.getMaxY() == std::max(extreme.y, other.y));
            REQUIRE(pcd.getMaxZ() == std::max(extreme.z, other.z));
        }
    }
}

TEST_CASE("updateBoundingBox keeps NaN only from the first point", "[PointCloud][PointCloudData]") {
    const size_t position = GENERATE(0u, 1u, 4u, 9u, 16u);
    std::vector<dai::Point3f> points(17, {1.f, 2.f, 3.f});
    points[position].x = std::numeric_limits<float>::quiet_NaN();
    points[12] = {-4.f, 8.f, 9.f};
    dai::PointCloudData pcd;
    pcd.setPoints(points);
    pcd.updateBoundingBox();
    REQUIRE(std::isnan(pcd.getMinX()) == (position == 0));
    REQUIRE(std::isnan(pcd.getMaxX()) == (position == 0));
    if(position > 0) REQUIRE(pcd.getMinX() == -4.f);
    REQUIRE(pcd.getMaxY() == 8.f);
    REQUIRE(pcd.getMaxZ() == 9.f);
}

TEST_CASE("Extrinsics getTransformationMatrix(false) uses measured translation, not spec", "[PointCloud][Extrinsics]") {
    dai::Extrinsics ext;
    ext.rotationMatrix = eye3();
    ext.translation = {1.0f, 2.0f, 3.0f};
    ext.specTranslation = {10.0f, 20.0f, 30.0f};
    ext.toCameraSocket = dai::CameraBoardSocket::CAM_C;

    auto matMeasured = ext.getTransformationMatrix(false, dai::LengthUnit::CENTIMETER);
    REQUIRE(matMeasured[0][3] == Catch::Approx(1.0f));
    REQUIRE(matMeasured[1][3] == Catch::Approx(2.0f));
    REQUIRE(matMeasured[2][3] == Catch::Approx(3.0f));

    auto matSpec = ext.getTransformationMatrix(true, dai::LengthUnit::CENTIMETER);
    REQUIRE(matSpec[0][3] == Catch::Approx(10.0f));
    REQUIRE(matSpec[1][3] == Catch::Approx(20.0f));
    REQUIRE(matSpec[2][3] == Catch::Approx(30.0f));

    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            float expected = (i == j) ? 1.0f : 0.0f;
            REQUIRE(matMeasured[i][j] == Catch::Approx(expected));
            REQUIRE(matSpec[i][j] == Catch::Approx(expected));
        }
    }
}

TEST_CASE("computePoints gives the points of the dense, compact and transform steps", "[PointCloud][Impl]") {
    const bool organized = GENERATE(true, false);
    const bool transformed = GENERATE(true, false);
    const uint32_t threads = GENERATE(0u, 1u, 3u, 7u);
    constexpr unsigned W = 32, H = 24;
    dai::node::PointCloud::Impl staged;
    dai::node::PointCloud::Impl fused;
    for(auto* impl : {&staged, &fused}) {
        impl->setIntrinsics(300.f, 300.f, 16.f, 12.f, W, H);
        impl->setLengthUnit(dai::LengthUnit::METER);
        if(transformed) impl->setExtrinsics({{0.995f, -0.0998f, 0, 0.5f}, {0.0998f, 0.995f, 0, -0.1f}, {0, 0, 1, 0.2f}, {0, 0, 0, 1}});
    }
    if(threads > 0) fused.useCPUMT(threads);
    auto depth = makeDepthGradient(W, H, 500, 6000);
    for(unsigned i = 0; i < W * H; i += 5) depth[i] = 0;
    std::vector<uint8_t> color(W * H * 3);
    for(size_t i = 0; i < color.size(); ++i) color[i] = static_cast<uint8_t>(i % 251);

    auto requireSameBytes = [&](auto expected, const auto& actual) {
        if(!organized) dai::node::PointCloud::Impl::compactValidPoints(expected);
        staged.applyTransformation(expected);
        REQUIRE(actual.size() == expected.size());
        REQUIRE(std::memcmp(actual.data(), expected.data(), actual.size() * sizeof(actual[0])) == 0);
    };
    std::vector<dai::Point3f> dense, points;
    staged.computePointCloudDense(asBytes(depth), dense);
    fused.computePoints(asBytes(depth), organized, points);
    requireSameBytes(dense, points);
    std::vector<dai::Point3fRGBA> denseColored, coloredPoints;
    staged.computePointCloudDenseColored(asBytes(depth), color.data(), denseColored);
    fused.computePoints(asBytes(depth), color.data(), organized, coloredPoints);
    requireSameBytes(denseColored, coloredPoints);
}

TEST_CASE("Sparse points match a per-pixel reference for every width, lens and depth range", "[PointCloud][Impl]") {
    const unsigned width = GENERATE(1u, 7u, 8u, 9u, 16u, 41u, 64u);
    const bool distorted = GENERATE(false, true);
    const bool transformed = GENERATE(false, true);
    const uint32_t threads = GENERATE(0u, 3u);
    const auto range = GENERATE(std::make_pair(0.f, 0.f), std::make_pair(350.f, 4500.f), std::make_pair(70000.f, 0.f));
    const bool allValid = GENERATE(false, true);
    constexpr unsigned HEIGHT = 10;
    CAPTURE(width, distorted, transformed, threads, range.first, range.second, allValid);

    dai::node::PointCloud::Impl impl;
    impl.setIntrinsics(61.3f, 59.7f, width / 2.f, 4.6f, width, HEIGHT);
    if(distorted) impl.setDistortion(dai::CameraModel::Perspective, {0.1f, -0.05f, 0.001f, -0.002f, 0.01f});
    if(transformed) impl.setExtrinsics({{0.995f, -0.0998f, 0, 12.5f}, {0.0998f, 0.995f, 0, -7.25f}, {0, 0, 1, 18.f}, {0, 0, 0, 1}});
    impl.setDepthRange(range.first, range.second);

    std::vector<uint8_t> unaligned(1 + width * HEIGHT * sizeof(uint16_t));
    std::vector<uint16_t> depth(width * HEIGHT);
    const uint16_t edges[] = {0, 1, 349, 350, 351, 4499, 4500, 4501, 32768, 65535, 0, 0, 1200};
    for(size_t i = 0; i < depth.size(); ++i) depth[i] = allValid ? static_cast<uint16_t>(400 + i) : edges[(i * 7 + i / 5) % std::size(edges)];
    std::memcpy(unaligned.data() + 1, depth.data(), depth.size() * sizeof(uint16_t));

    std::vector<dai::Point3f> expected;
    impl.computePointCloudDense(asBytes(depth), expected);
    dai::node::PointCloud::Impl::compactValidPoints(expected);
    impl.applyTransformation(expected);

    if(threads > 0) impl.useCPUMT(threads);
    std::vector<dai::Point3f> points(depth.size() + 1, {-1.f, -2.f, -3.f});
    const dai::Point3f* behindOutput = points.data() + depth.size();
    impl.computePoints(unaligned.data() + 1, false, points);
    REQUIRE(behindOutput->x == -1.f);
    REQUIRE(points.size() == expected.size());
    REQUIRE(std::equal(points.begin(), points.end(), expected.begin(), [](const auto& a, const auto& b) { return a.x == b.x && a.y == b.y && a.z == b.z; }));
}

TEST_CASE("Sparse points keep their depth where the lens model has no ray", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;
    impl.setIntrinsics(4.f, 4.f, 0.f, 0.f, 9, 2);
    impl.setDistortion(dai::CameraModel::Perspective, {-1.f});
    std::vector<dai::Point3f> points;
    const auto depth = makeConstantDepth(9, 2, 100);
    impl.computePoints(asBytes(depth), false, points);
    REQUIRE(points.size() == 18);
    REQUIRE_FALSE(std::isfinite(points[4].x));
    for(const auto& point : points) REQUIRE(point.z == 100.f);
}
