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

// ============================================================================
// Helpers: synthetic depth images
// ============================================================================
namespace {

/// Create a uint16 depth image filled with a constant depth (in mm).
std::vector<uint16_t> makeConstantDepth(unsigned int w, unsigned int h, uint16_t depthMm) {
    return std::vector<uint16_t>(w * h, depthMm);
}

/// Depth image with every Nth pixel set to 0 (invalid).
std::vector<uint16_t> makeDepthWithHoles(unsigned int w, unsigned int h, uint16_t depthMm, unsigned int holeEveryN) {
    std::vector<uint16_t> img(w * h);
    for(unsigned int i = 0; i < w * h; ++i) {
        img[i] = (i % holeEveryN == 0) ? 0 : depthMm;
    }
    return img;
}

/// Depth gradient: depth increases linearly along rows.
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

/// Convenience: run Impl dense compute on a synthetic depth image.
std::vector<dai::Point3f> computeDense(dai::node::PointCloud::Impl& impl, const std::vector<uint16_t>& depthImg) {
    std::vector<dai::Point3f> pts;
    impl.computePointCloudDense(asBytes(depthImg), pts);
    return pts;
}

/// Identity 3×3 rotation matrix.
std::vector<std::vector<float>> eye3() {
    return {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
}

/// 90° rotation around the Y axis.
std::vector<std::vector<float>> rot90y() {
    return {{0, 0, 1}, {0, 1, 0}, {-1, 0, 0}};
}

/// Standard intrinsics used in CalibrationHandler tests.
std::vector<std::vector<float>> defaultIntrinsics() {
    return {{500.f, 0.f, 320.f}, {0.f, 500.f, 240.f}, {0.f, 0.f, 1.f}};
}

/// Build a CalibrationHandler with two cameras on a straight chain.
///   CAM_B  --(R, T_cm, specT_cm)--> CAM_C  --> AUTO (origin)
/// Returns the handler ready for getCameraExtrinsics().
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

TEST_CASE("Distorted depth is undistorted before deprojection", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;
    constexpr unsigned W = 5, H = 3;
    constexpr float DEPTH_MM = 1000.f;
    constexpr float EXPECTED_UNDISTORTED_X_MM = 19.282993f;
    impl.setIntrinsics(100.f, 100.f, 2.f, 1.f, W, H);
    impl.setDistortion(dai::CameraModel::Perspective, {100.f});

    const auto points = computeDense(impl, makeConstantDepth(W, H, static_cast<uint16_t>(DEPTH_MM)));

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

    // Updating intrinsics must rebuild the cached rays.
    impl.setIntrinsics(200.f, 100.f, 1.f, 0.f, W, H);
    const auto updatedPoints = computeDense(impl, makeConstantDepth(W, H, static_cast<uint16_t>(DEPTH_MM)));
    REQUIRE(updatedPoints[1 * W + 4].x < EXPECTED_UNDISTORTED_X_MM);
}

TEST_CASE("Fisheye depth is undistorted before deprojection", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;
    constexpr unsigned W = 3, H = 1;
    impl.setIntrinsics(100.f, 100.f, 1.f, 0.f, W, H);
    impl.setDistortion(dai::CameraModel::Fisheye, {0.5f, 0.0f, 0.0f, 0.0f});

    const auto points = computeDense(impl, makeConstantDepth(W, H, 1000));

    REQUIRE(points[2].x < 10.f);
    REQUIRE(points[2].y == Catch::Approx(0.f));
    REQUIRE(points[2].z == Catch::Approx(1000.f));
}

TEST_CASE("Unsupported distortion models are rejected by PointCloud", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;
    impl.setIntrinsics(100.f, 100.f, 1.f, 0.f, 3, 1);

    REQUIRE_THROWS_WITH(impl.setDistortion(dai::CameraModel::RadialDivision, {0.1f}), "PointCloud does not support distortion model: RadialDivision");
    REQUIRE_THROWS_WITH(impl.setDistortion(dai::CameraModel::Equirectangular, {0.1f}), "PointCloud does not support distortion model: Equirectangular");
}

// ============================================================================
// Length-unit scaling: mm (default), meters, centimeters
// ============================================================================
TEST_CASE("Length unit changes scale Z values correctly", "[PointCloud][Impl][LengthUnit]") {
    constexpr unsigned W = 2, H = 2;
    constexpr uint16_t DEPTH_MM = 5000;  // 5 m

    auto depth = makeConstantDepth(W, H, DEPTH_MM);

    SECTION("Default (mm): z == 5000") {
        dai::node::PointCloud::Impl impl;
        impl.setIntrinsics(100.f, 100.f, 1.f, 1.f, W, H);
        auto pts = computeDense(impl, depth);
        REQUIRE(pts[0].z == Catch::Approx(5000.f));
    }
    SECTION("Meters: z == 5") {
        dai::node::PointCloud::Impl impl;
        impl.setIntrinsics(100.f, 100.f, 1.f, 1.f, W, H);
        impl.setLengthUnit(dai::LengthUnit::METER);
        auto pts = computeDense(impl, depth);
        REQUIRE(pts[0].z == Catch::Approx(5.f));
    }
    SECTION("Centimeters: z == 500") {
        dai::node::PointCloud::Impl impl;
        impl.setIntrinsics(100.f, 100.f, 1.f, 1.f, W, H);
        impl.setLengthUnit(dai::LengthUnit::CENTIMETER);
        auto pts = computeDense(impl, depth);
        REQUIRE(pts[0].z == Catch::Approx(500.f));
    }
    SECTION("Feet: z ≈ 16.4042") {
        dai::node::PointCloud::Impl impl;
        impl.setIntrinsics(100.f, 100.f, 1.f, 1.f, W, H);
        impl.setLengthUnit(dai::LengthUnit::FOOT);
        auto pts = computeDense(impl, depth);
        REQUIRE(pts[0].z == Catch::Approx(16.4042f).epsilon(0.01));
    }
    SECTION("Inches: z ≈ 196.8505") {
        dai::node::PointCloud::Impl impl;
        impl.setIntrinsics(100.f, 100.f, 1.f, 1.f, W, H);
        impl.setLengthUnit(dai::LengthUnit::INCH);
        auto pts = computeDense(impl, depth);
        REQUIRE(pts[0].z == Catch::Approx(196.8505f).epsilon(0.01));
    }
}

// ============================================================================
// Camera-to-camera: 90° rotation around Y + translation
// ============================================================================
TEST_CASE("Camera-to-camera 90-deg Y rotation with translation", "[PointCloud][CalibrationHandler][CameraExtrinsics]") {
    // 90° around Y: x→z, z→-x
    auto handler = makeTwoCameraHandler(rot90y(), {0.f, 0.f, 10.f});  // 10 cm Z translation

    auto mat = handler.getCameraExtrinsics(dai::CameraBoardSocket::CAM_B, dai::CameraBoardSocket::CAM_C, false, dai::LengthUnit::MILLIMETER);

    // Rotation block
    REQUIRE(mat[0][0] == Catch::Approx(0.f).margin(1e-6));
    REQUIRE(mat[0][2] == Catch::Approx(1.f));
    REQUIRE(mat[2][0] == Catch::Approx(-1.f));
    // Translation: 10 cm → 100 mm in Z
    REQUIRE(mat[0][3] == Catch::Approx(0.f).margin(1e-4));
    REQUIRE(mat[2][3] == Catch::Approx(100.f));

    // Apply to a single known point (0, 0, 1000 mm)
    dai::node::PointCloud::Impl impl;
    impl.setExtrinsics(mat);
    std::vector<dai::Point3f> pts = {{0.f, 0.f, 1000.f}};
    impl.applyTransformation(pts);

    // R_90y * (0,0,1000) + (0,0,100) = (1000, 0, 0) + (0, 0, 100) = (1000, 0, 100)
    REQUIRE(pts[0].x == Catch::Approx(1000.f));
    REQUIRE(pts[0].y == Catch::Approx(0.f));
    REQUIRE(pts[0].z == Catch::Approx(100.f));
}

// ############################################################################
//  COLORIZED POINT CLOUD TESTS
// ############################################################################

namespace {

/// Create an RGB888i color image with per-pixel gradient (r,g,b vary with index).
std::vector<uint8_t> makeGradientColor(unsigned int w, unsigned int h) {
    std::vector<uint8_t> img(w * h * 3);
    for(unsigned int i = 0; i < w * h; ++i) {
        img[i * 3 + 0] = static_cast<uint8_t>(i % 256);
        img[i * 3 + 1] = static_cast<uint8_t>((i * 3) % 256);
        img[i * 3 + 2] = static_cast<uint8_t>((i * 7) % 256);
    }
    return img;
}

/// Convenience: run Impl dense colored compute on synthetic depth + color images.
std::vector<dai::Point3fRGBA> computeDenseColored(dai::node::PointCloud::Impl& impl,
                                                  const std::vector<uint16_t>& depthImg,
                                                  const std::vector<uint8_t>& colorImg) {
    std::vector<dai::Point3fRGBA> pts;
    impl.computePointCloudDenseColored(asBytes(depthImg), colorImg.data(), pts);
    return pts;
}

}  // namespace

// ============================================================================
// Colored dense compute throws without intrinsics
// ============================================================================
TEST_CASE("Colored dense compute throws without intrinsics", "[PointCloud][Impl][Colored]") {
    dai::node::PointCloud::Impl impl;
    std::vector<uint16_t> d(4, 1000);
    const std::vector<uint8_t> color(2 * 2 * 3);
    std::vector<dai::Point3fRGBA> pts;
    REQUIRE_THROWS_AS(impl.computePointCloudDenseColored(asBytes(d), color.data(), pts), std::runtime_error);
}

// ============================================================================
// Colored filterValidPoints: only z > 0 kept, colors preserved
// ============================================================================
TEST_CASE("Colored filterValidPoints keeps only z > 0", "[PointCloud][Impl][Colored][Filter]") {
    dai::node::PointCloud::Impl impl;
    constexpr unsigned W = 8, H = 8;
    impl.setIntrinsics(200.f, 200.f, 4.f, 4.f, W, H);

    auto depth = makeDepthWithHoles(W, H, 2000, 4);
    auto color = makeGradientColor(W, H);
    auto dense = computeDenseColored(impl, depth, color);

    auto sparse = impl.filterValidPoints(dense);

    // No point with z <= 0 in sparse output
    for(const auto& p : sparse) {
        REQUIRE(p.z > 0.f);
    }

    // Count: every 4th pixel is a hole
    size_t expectedHoles = 0;
    for(unsigned int i = 0; i < W * H; ++i) {
        if(i % 4 == 0) expectedHoles++;
    }
    REQUIRE(sparse.size() == W * H - expectedHoles);

    // Verify colors match corresponding dense entries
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

// ============================================================================
// setIntrinsics rejects zero focal lengths
// ============================================================================
TEST_CASE("setIntrinsics rejects zero focal lengths", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;

    SECTION("fx = 0") {
        REQUIRE_THROWS_AS(impl.setIntrinsics(0.f, 100.f, 2.f, 2.f, 4, 4), std::runtime_error);
    }
    SECTION("fy = 0") {
        REQUIRE_THROWS_AS(impl.setIntrinsics(100.f, 0.f, 2.f, 2.f, 4, 4), std::runtime_error);
    }
    SECTION("both = 0") {
        REQUIRE_THROWS_AS(impl.setIntrinsics(0.f, 0.f, 2.f, 2.f, 4, 4), std::runtime_error);
    }
}

// ============================================================================
// clearExtrinsics: transform no-ops after clear
// ============================================================================
TEST_CASE("clearExtrinsics disables transformation", "[PointCloud][Impl][Transform]") {
    dai::node::PointCloud::Impl impl;
    impl.setExtrinsics({{1, 0, 0, 100}, {0, 1, 0, 200}, {0, 0, 1, 300}, {0, 0, 0, 1}});

    std::vector<dai::Point3f> pts = {{1.f, 2.f, 3.f}};
    impl.applyTransformation(pts);
    // After applying, values are shifted
    REQUIRE(pts[0].x == Catch::Approx(101.f));

    // Reset and re-apply
    impl.clearExtrinsics();
    std::vector<dai::Point3f> pts2 = {{1.f, 2.f, 3.f}};
    impl.applyTransformation(pts2);
    // Should be unchanged
    REQUIRE(pts2[0].x == Catch::Approx(1.f));
    REQUIRE(pts2[0].y == Catch::Approx(2.f));
    REQUIRE(pts2[0].z == Catch::Approx(3.f));
}

// ============================================================================
// MT with height smaller than thread count
// ============================================================================
TEST_CASE("CPU_MT with height < threadNum produces correct output", "[PointCloud][Impl][MT]") {
    dai::node::PointCloud::Impl impl;
    constexpr unsigned W = 8, H = 2;  // Only 2 rows but 8 threads
    impl.setIntrinsics(100.f, 100.f, 4.f, 1.f, W, H);
    impl.useCPUMT(8);

    auto depth = makeConstantDepth(W, H, 1000);
    auto pts = computeDense(impl, depth);

    REQUIRE(pts.size() == W * H);
    for(const auto& p : pts) {
        REQUIRE(p.z == Catch::Approx(1000.f));
    }

    // Verify against single-threaded reference
    dai::node::PointCloud::Impl implST;
    implST.setIntrinsics(100.f, 100.f, 4.f, 1.f, W, H);
    implST.useCPU();
    auto ptsST = computeDense(implST, depth);

    for(size_t i = 0; i < pts.size(); ++i) {
        REQUIRE(pts[i].x == Catch::Approx(ptsST[i].x));
        REQUIRE(pts[i].y == Catch::Approx(ptsST[i].y));
        REQUIRE(pts[i].z == Catch::Approx(ptsST[i].z));
    }
}

// ============================================================================
// Re-setting intrinsics with different resolution
// ============================================================================
TEST_CASE("Reinitialize intrinsics with different resolution", "[PointCloud][Impl]") {
    dai::node::PointCloud::Impl impl;

    // First: 4x4
    impl.setIntrinsics(100.f, 100.f, 2.f, 2.f, 4, 4);
    auto depth4 = makeConstantDepth(4, 4, 1000);
    auto pts4 = computeDense(impl, depth4);
    REQUIRE(pts4.size() == 16);

    // Re-set to 8x8
    impl.setIntrinsics(200.f, 200.f, 4.f, 4.f, 8, 8);
    auto depth8 = makeConstantDepth(8, 8, 2000);
    auto pts8 = computeDense(impl, depth8);
    REQUIRE(pts8.size() == 64);

    for(const auto& p : pts8) {
        REQUIRE(p.z == Catch::Approx(2000.f));
    }

    // Centre pixel of new resolution
    auto& centre = pts8[4 * 8 + 4];
    REQUIRE(centre.x == Catch::Approx(0.f));
    REQUIRE(centre.y == Catch::Approx(0.f));
}

// ============================================================================
// updateBoundingBox on empty PointCloudData
// ============================================================================
TEST_CASE("updateBoundingBox on empty PointCloudData", "[PointCloud][PointCloudData]") {
    dai::PointCloudData pcd;
    // No points set -- should not crash, bounds should be 0
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(0.f));
    REQUIRE(pcd.getMinY() == Catch::Approx(0.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(0.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(0.f));
    REQUIRE(pcd.getMaxY() == Catch::Approx(0.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(0.f));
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

// ============================================================================
// updateBoundingBox on colored PointCloudData
// ============================================================================
TEST_CASE("updateBoundingBox on colored PointCloudData", "[PointCloud][PointCloudData][Colored]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3fRGBA> pts = {
        {-5.f, -3.f, 1.f, 255, 0, 0, 255},
        {10.f, 7.f, 8.f, 0, 255, 0, 255},
        {2.f, -1.f, 4.f, 0, 0, 255, 255},
    };
    pcd.setPointsRGB(pts);
    pcd.setWidth(3).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(-5.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(10.f));
    REQUIRE(pcd.getMinY() == Catch::Approx(-3.f));
    REQUIRE(pcd.getMaxY() == Catch::Approx(7.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(1.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(8.f));
}

// ============================================================================
// Frame extrinsics: getTransformationMatrix(false) uses measured translation
// ============================================================================
TEST_CASE("Extrinsics getTransformationMatrix(false) uses measured translation, not spec", "[PointCloud][Extrinsics]") {
    // Create extrinsics with different measured and spec translation values
    dai::Extrinsics ext;
    ext.rotationMatrix = eye3();
    ext.translation = {1.0f, 2.0f, 3.0f};         // measured (calibrated)
    ext.specTranslation = {10.0f, 20.0f, 30.0f};  // spec (CAD design)
    ext.toCameraSocket = dai::CameraBoardSocket::CAM_C;

    // getTransformationMatrix(false) should use measured translation
    auto matMeasured = ext.getTransformationMatrix(false, dai::LengthUnit::CENTIMETER);
    REQUIRE(matMeasured[0][3] == Catch::Approx(1.0f));
    REQUIRE(matMeasured[1][3] == Catch::Approx(2.0f));
    REQUIRE(matMeasured[2][3] == Catch::Approx(3.0f));

    // getTransformationMatrix(true) should use spec translation
    auto matSpec = ext.getTransformationMatrix(true, dai::LengthUnit::CENTIMETER);
    REQUIRE(matSpec[0][3] == Catch::Approx(10.0f));
    REQUIRE(matSpec[1][3] == Catch::Approx(20.0f));
    REQUIRE(matSpec[2][3] == Catch::Approx(30.0f));

    // Verify rotation part is identity in both cases
    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            float expected = (i == j) ? 1.0f : 0.0f;
            REQUIRE(matMeasured[i][j] == Catch::Approx(expected));
            REQUIRE(matSpec[i][j] == Catch::Approx(expected));
        }
    }
}

// ============================================================================
// PointCloudConfig: new overloads preserve the current useSpecTranslation value
// ============================================================================
TEST_CASE("PointCloudConfig overloads preserve useSpecTranslation behavior", "[PointCloud][Config]") {
    dai::PointCloudConfig cfg;

    REQUIRE_FALSE(cfg.getUseSpecTranslation());

    cfg.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_A);
    REQUIRE(cfg.getCoordinateSystemType() == dai::PointCloudConfig::CoordinateSystemType::CAMERA_SOCKET);
    REQUIRE(cfg.getTargetCameraSocket() == dai::CameraBoardSocket::CAM_A);
    REQUIRE_FALSE(cfg.getUseSpecTranslation());

    cfg.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_B, false);
    REQUIRE_FALSE(cfg.getUseSpecTranslation());

    cfg.setTargetCoordinateSystem(dai::HousingCoordinateSystem::VESA_A);
    REQUIRE(cfg.getCoordinateSystemType() == dai::PointCloudConfig::CoordinateSystemType::HOUSING);
    REQUIRE(cfg.getTargetHousingCS() == dai::HousingCoordinateSystem::VESA_A);
    REQUIRE_FALSE(cfg.getUseSpecTranslation());

    cfg.setTargetCoordinateSystem(dai::HousingCoordinateSystem::VESA_B, true);
    REQUIRE(cfg.getUseSpecTranslation());
}

TEST_CASE("computePoints gives the points of the dense, compact and transform steps", "[PointCloud][Impl]") {
    const bool organized = GENERATE(true, false);
    const bool transformed = GENERATE(true, false);
    const uint32_t threads = GENERATE(0u, 1u, 3u, 7u);  // 0: single-threaded CPU; 7 does not divide the 24 rows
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
    std::vector<dai::Point3f> points(depth.size() + 1, {-1.f, -2.f, -3.f});  // The last one stays in the capacity, right behind the output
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
