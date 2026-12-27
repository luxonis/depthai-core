#include "depthai/pipeline/datatype/PointCloudData.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/pipeline/datatype/PointCloudConfig.hpp"
#include "depthai/pipeline/node/PointCloud.hpp"
#include "depthai/properties/ImageManipProperties.hpp"
#include "depthai/properties/PointCloudProperties.hpp"
#include "depthai/utility/Serialization.hpp"
#include "pipeline/node/VoxelGrid.hpp"

namespace {

// Frozen pre-refactor schema: catches both wire-format and default-value regressions.
struct LegacyPointCloudProperties {
    enum class ComputeMethod : std::int32_t { CPU = 0, CPU_MT = 1, GPU = 2 };
    dai::PointCloudConfig initialConfig;
    int numFramesPool = 4;
    ComputeMethod computeMethod = ComputeMethod::CPU;
    std::uint32_t numThreads = 2;
    std::uint32_t gpuDevice = 0;
    DEPTHAI_SERIALIZE(LegacyPointCloudProperties, initialConfig, numFramesPool, computeMethod, numThreads, gpuDevice);
};

/// Build a simple grid of Point3f for PointCloudData tests.
std::vector<dai::Point3f> makePointGrid(unsigned int w, unsigned int h, float z) {
    std::vector<dai::Point3f> pts;
    pts.reserve(w * h);
    for(unsigned int r = 0; r < h; ++r)
        for(unsigned int c = 0; c < w; ++c) pts.emplace_back(static_cast<float>(c), static_cast<float>(r), z);
    return pts;
}

}  // namespace

// ============================================================================
// PointCloudData – XYZ roundtrip through setPoints / getPoints
// ============================================================================
TEST_CASE("PointCloudData setPoints/getPoints roundtrip", "[PointCloudData]") {
    dai::PointCloudData pcd;
    auto src = makePointGrid(8, 8, 2.5f);
    pcd.setPoints(src);
    pcd.setWidth(8).setHeight(8);

    auto out = pcd.getPoints();
    REQUIRE(out.size() == src.size());
    for(size_t i = 0; i < src.size(); ++i) {
        REQUIRE(out[i].x == Catch::Approx(src[i].x));
        REQUIRE(out[i].y == Catch::Approx(src[i].y));
        REQUIRE(out[i].z == Catch::Approx(src[i].z));
    }
    REQUIRE_FALSE(pcd.isColor());
}

// ============================================================================
// PointCloudData – RGBA roundtrip
// ============================================================================
TEST_CASE("PointCloudData RGBA roundtrip", "[PointCloudData][Color]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3fRGBA> src;
    for(int i = 0; i < 12; ++i) src.emplace_back(float(i), float(i + 1), float(i + 2), uint8_t(i * 10), uint8_t(i * 20), uint8_t(i * 5), 255);
    pcd.setPointsRGB(src);
    pcd.setWidth(4).setHeight(3);  // 4×3 organized cloud matching 12 points
    REQUIRE(pcd.isColor());

    auto out = pcd.getPointsRGB();
    REQUIRE(out.size() == src.size());
    for(size_t i = 0; i < src.size(); ++i) {
        REQUIRE(out[i].x == Catch::Approx(src[i].x));
        REQUIRE(out[i].r == src[i].r);
        REQUIRE(out[i].a == 255);
    }
}

TEST_CASE("PointCloudData getPointsRGB throws when not color", "[PointCloudData][Color]") {
    dai::PointCloudData pcd;
    pcd.setPoints(makePointGrid(2, 2, 1.f));
    REQUIRE_THROWS_AS(pcd.getPointsRGB(), std::runtime_error);
}

// ============================================================================
// PointCloudData – getPoints extracts XYZ from RGBA data
// ============================================================================
TEST_CASE("PointCloudData getPoints on color data returns XYZ only", "[PointCloudData][Color]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3fRGBA> src = {{1.f, 2.f, 3.f, 10, 20, 30, 255}, {4.f, 5.f, 6.f, 40, 50, 60, 255}};
    pcd.setPointsRGB(src);
    pcd.setWidth(2).setHeight(1);

    auto xyz = pcd.getPoints();
    REQUIRE(xyz.size() == 2);
    REQUIRE(xyz[0].x == Catch::Approx(1.f));
    REQUIRE(xyz[1].z == Catch::Approx(6.f));
}

// ============================================================================
// PointCloudData – metadata setters and chaining
// ============================================================================
TEST_CASE("PointCloudData bounding box and metadata", "[PointCloudData][Metadata]") {
    dai::PointCloudData pcd;

    pcd.setMinX(-5.f).setMinY(-10.f).setMinZ(0.1f).setMaxX(5.f).setMaxY(10.f).setMaxZ(100.f).setInstanceNum(3);

    REQUIRE(pcd.getMinX() == Catch::Approx(-5.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(100.f));
    REQUIRE(pcd.getInstanceNum() == 3);
}

// ============================================================================
// PointCloudData – updateBoundingBox
// ============================================================================
TEST_CASE("updateBoundingBox on XYZ points", "[PointCloudData][BoundingBox]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3f> pts = {{-3.f, 1.f, 2.f}, {5.f, -7.f, 10.f}, {0.f, 4.f, 0.5f}};
    pcd.setPoints(pts);
    pcd.setWidth(3).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(-3.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(5.f));
    REQUIRE(pcd.getMinY() == Catch::Approx(-7.f));
    REQUIRE(pcd.getMaxY() == Catch::Approx(4.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(0.5f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(10.f));
}

TEST_CASE("updateBoundingBox includes points with non-positive z", "[PointCloudData][BoundingBox]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3f> pts = {{-100.f, -200.f, 0.f}, {999.f, 999.f, -1.f}, {2.f, 3.f, 4.f}};
    pcd.setPoints(pts);
    pcd.setWidth(3).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(-100.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(999.f));
    REQUIRE(pcd.getMinY() == Catch::Approx(-200.f));
    REQUIRE(pcd.getMaxY() == Catch::Approx(999.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(-1.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(4.f));
}

TEST_CASE("updateBoundingBox includes all points regardless of z sign", "[PointCloudData][BoundingBox]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3f> pts = {{1.f, 2.f, 0.f}, {-1.f, -2.f, -5.f}};
    pcd.setPoints(pts);
    pcd.setWidth(2).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(-1.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(1.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(-5.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(0.f));
}

TEST_CASE("updateBoundingBox empty cloud yields zeros", "[PointCloudData][BoundingBox]") {
    dai::PointCloudData pcd;
    pcd.setPoints({});
    pcd.setWidth(0).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == 0.f);
    REQUIRE(pcd.getMaxZ() == 0.f);
}

TEST_CASE("updateBoundingBox on RGBA points", "[PointCloudData][BoundingBox][Color]") {
    dai::PointCloudData pcd;
    std::vector<dai::Point3fRGBA> pts = {
        {1.f, 2.f, 3.f, 0, 0, 0, 255},
        {-4.f, 5.f, 0.1f, 0, 0, 0, 255},
        {10.f, -8.f, 20.f, 0, 0, 0, 255},
        {0.f, 0.f, 0.f, 0, 0, 0, 255},
    };
    pcd.setPointsRGB(pts);
    pcd.setWidth(4).setHeight(1);
    pcd.updateBoundingBox();

    REQUIRE(pcd.getMinX() == Catch::Approx(-4.f));
    REQUIRE(pcd.getMaxX() == Catch::Approx(10.f));
    REQUIRE(pcd.getMinY() == Catch::Approx(-8.f));
    REQUIRE(pcd.getMaxY() == Catch::Approx(5.f));
    REQUIRE(pcd.getMinZ() == Catch::Approx(0.f));
    REQUIRE(pcd.getMaxZ() == Catch::Approx(20.f));
}

TEST_CASE("updateBoundingBox counts each point, a NaN only in the first point and no rest of bytes", "[PointCloudData][BoundingBox]") {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const auto box = [](const dai::PointCloudData& p) {
        return std::array<float, 6>{p.getMinX(), p.getMinY(), p.getMinZ(), p.getMaxX(), p.getMaxY(), p.getMaxZ()};
    };
    std::vector<dai::Point3f> pts(13, dai::Point3f{1.f, 2.f, 3.f});
    pts[1] = {nan, nan, nan};
    pts[5] = {-4.f, 7.f, 0.5f};
    pts[10] = {6.f, -9.f, 8.f};
    pts[12] = {-5.f, 2.5f, 9.f};
    dai::PointCloudData pcd;
    pcd.setPoints(pts);
    pcd.updateBoundingBox();
    CHECK(box(pcd) == std::array<float, 6>{-5.f, -9.f, 0.5f, 6.f, 7.f, 9.f});

    pts[0].x = nan;
    pcd.setPoints(pts);
    pcd.updateBoundingBox();
    CHECK(std::isnan(pcd.getMinX()));
    CHECK(std::isnan(pcd.getMaxX()));
    CHECK(pcd.getMinY() == -9.f);

    std::vector<dai::Point3fRGBA> rgba(7, dai::Point3fRGBA{1.f, 2.f, 3.f, 255, 255, 255, 255});
    rgba[2] = {-2.f, 3.f, -1.f, 0, 0, 0, 0};
    rgba[6] = {4.f, -6.f, 5.f, 255, 255, 255, 255};
    pcd.setPointsRGB(rgba);
    std::vector<std::uint8_t> bytes(rgba.size() * sizeof(dai::Point3fRGBA) + 3 * sizeof(float));
    std::memcpy(bytes.data(), rgba.data(), rgba.size() * sizeof(dai::Point3fRGBA));
    const float rest[3] = {-100.f, -100.f, -100.f};
    std::memcpy(bytes.data() + rgba.size() * sizeof(dai::Point3fRGBA), rest, sizeof rest);
    pcd.setData(bytes);
    pcd.updateBoundingBox();
    CHECK(box(pcd) == std::array<float, 6>{-2.f, -6.f, -1.f, 4.f, 3.f, 5.f});
}

TEST_CASE("updateBoundingBox returns *this for chaining", "[PointCloudData][BoundingBox]") {
    dai::PointCloudData pcd;
    pcd.setPoints({{1.f, 2.f, 3.f}});
    pcd.setWidth(1).setHeight(1);

    // Should be chainable
    auto& ref = pcd.updateBoundingBox();
    REQUIRE(&ref == &pcd);
    REQUIRE(pcd.getMinZ() == Catch::Approx(3.f));
}

// ============================================================================
// PointCloudData – serialization roundtrip
// ============================================================================
TEST_CASE("PointCloudData metadata serialization roundtrip", "[PointCloudData][Serialization]") {
    dai::PointCloudData pcd;
    pcd.setWidth(640).setHeight(480).setInstanceNum(7);
    pcd.setMinX(-100.f).setMaxX(100.f).setMinY(-50.f).setMaxY(50.f).setMinZ(0.5f).setMaxZ(20.f);
    pcd.setSequenceNum(42);

    std::vector<uint8_t> meta;
    dai::DatatypeEnum dt;
    pcd.serialize(meta, dt);
    REQUIRE(dt == dai::DatatypeEnum::PointCloudData);
    REQUIRE_FALSE(meta.empty());

    dai::PointCloudData pcd2;
    dai::utility::deserialize(meta, pcd2);

    REQUIRE(pcd2.getWidth() == 640);
    REQUIRE(pcd2.getHeight() == 480);
    REQUIRE(pcd2.getInstanceNum() == 7);
    REQUIRE(pcd2.getMinX() == Catch::Approx(-100.f));
    REQUIRE(pcd2.getMaxZ() == Catch::Approx(20.f));
    REQUIRE(pcd2.getSequenceNum() == 42);
}

// ============================================================================
// PointCloudConfig – defaults and setters
// ============================================================================
TEST_CASE("PointCloudConfig defaults and setters", "[PointCloudConfig]") {
    dai::PointCloudConfig cfg;

    // Default is not organized (filter invalid points)
    REQUIRE_FALSE(cfg.getOrganized());

    // Default length unit is MILLIMETER
    REQUIRE(cfg.getLengthUnit() == dai::LengthUnit::MILLIMETER);

    // Default is identity matrix
    auto m = cfg.getTransformationMatrix();
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j) REQUIRE(m[i][j] == Catch::Approx(i == j ? 1.f : 0.f));

    cfg.setOrganized(true);
    REQUIRE(cfg.getOrganized());

    cfg.setLengthUnit(dai::LengthUnit::METER);
    REQUIRE(cfg.getLengthUnit() == dai::LengthUnit::METER);

    std::array<std::array<float, 4>, 4> mat = {{{0, -1, 0, 1}, {1, 0, 0, 2}, {0, 0, 1, 3}, {0, 0, 0, 1}}};
    cfg.setTransformationMatrix(mat);
    auto out = cfg.getTransformationMatrix();
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j) REQUIRE(out[i][j] == Catch::Approx(mat[i][j]));
}

// ============================================================================
// PointCloudConfig – serialization roundtrip
// ============================================================================
TEST_CASE("PointCloudConfig serialization roundtrip", "[PointCloudConfig][Serialization]") {
    dai::PointCloudConfig cfg;
    cfg.setOrganized(true);
    cfg.setLengthUnit(dai::LengthUnit::METER);
    cfg.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_A, false);
    std::array<std::array<float, 4>, 4> mat = {{{0.5f, 0, 0, 1}, {0, 0.5f, 0, 2}, {0, 0, 0.5f, 3}, {0, 0, 0, 1}}};
    cfg.setTransformationMatrix(mat);

    std::vector<uint8_t> meta;
    dai::DatatypeEnum dt;
    cfg.setMinDistance(0.35f).setMaxDistance(4.5f).setVoxelSize(0.05f);
    cfg.serialize(meta, dt);
    REQUIRE(dt == dai::DatatypeEnum::PointCloudConfig);
    REQUIRE_FALSE(meta.empty());

    dai::PointCloudConfig cfg2;
    dai::utility::deserialize(meta, cfg2);
    REQUIRE(cfg2.getMinDistance() == 0.35f);
    REQUIRE(cfg2.getMaxDistance() == 4.5f);
    REQUIRE(cfg2.getVoxelSize() == 0.05f);
    REQUIRE(cfg2.getOrganized());
    REQUIRE(cfg2.getLengthUnit() == dai::LengthUnit::METER);
    REQUIRE(cfg2.getCoordinateSystemType() == dai::PointCloudConfig::CoordinateSystemType::CAMERA_SOCKET);
    REQUIRE(cfg2.getTargetCameraSocket() == dai::CameraBoardSocket::CAM_A);
    REQUIRE_FALSE(cfg2.getUseSpecTranslation());
    auto out = cfg2.getTransformationMatrix();
    for(int i = 0; i < 4; ++i)
        for(int j = 0; j < 4; ++j) REQUIRE(out[i][j] == Catch::Approx(mat[i][j]));
}

// ============================================================================
// PointCloudProperties – defaults and serialization roundtrip
// ============================================================================
TEST_CASE("PointCloudProperties defaults and serialization", "[PointCloudProperties]") {
    dai::PointCloudProperties props;
    REQUIRE(props.numFramesPool == 4);
    REQUIRE(props.computeMethod == dai::PointCloudProperties::ComputeMethod::CPU);
    REQUIRE(props.numThreads == 2);
    REQUIRE_FALSE(props.initialConfig.getOrganized());  // default organized=false

    props.numFramesPool = 16;
    props.computeMethod = dai::PointCloudProperties::ComputeMethod::GPU;
    props.numThreads = 3;
    props.gpuDevice = 2;
    props.initialConfig.setOrganized(true);
    props.initialConfig.setLengthUnit(dai::LengthUnit::METER);
    props.initialConfig.setTargetCoordinateSystem(dai::CameraBoardSocket::CAM_A, false);
    std::array<std::array<float, 4>, 4> mat = {{{0.f, -1.f, 0.f, 10.f}, {1.f, 0.f, 0.f, 20.f}, {0.f, 0.f, 1.f, 30.f}, {0.f, 0.f, 0.f, 1.f}}};
    props.initialConfig.setTransformationMatrix(mat);

    auto ser = dai::utility::serialize(props);
    dai::PointCloudProperties props2;
    dai::utility::deserialize(ser, props2);
    REQUIRE(props2.numFramesPool == 16);
    REQUIRE(props2.computeMethod == dai::PointCloudProperties::ComputeMethod::GPU);
    REQUIRE(props2.numThreads == 3);
    REQUIRE(props2.gpuDevice == 2);
    REQUIRE(props2.initialConfig.getOrganized());
    REQUIRE(props2.initialConfig.getLengthUnit() == dai::LengthUnit::METER);
    REQUIRE(props2.initialConfig.getCoordinateSystemType() == dai::PointCloudConfig::CoordinateSystemType::CAMERA_SOCKET);
    REQUIRE(props2.initialConfig.getTargetCameraSocket() == dai::CameraBoardSocket::CAM_A);
    REQUIRE_FALSE(props2.initialConfig.getUseSpecTranslation());

    auto out = props2.initialConfig.getTransformationMatrix();
    for(int i = 0; i < 4; ++i) {
        for(int j = 0; j < 4; ++j) {
            REQUIRE(out[i][j] == Catch::Approx(mat[i][j]));
        }
    }
}

// ============================================================================
// Point3f / Point3fRGBA compile-time sizes
// ============================================================================
TEST_CASE("Point3f and Point3fRGBA sizes", "[Point3f]") {
    static_assert(sizeof(dai::Point3f) == 12, "Point3f must be 12 bytes");
    static_assert(sizeof(dai::Point3fRGBA) == 16, "Point3fRGBA must be 16 bytes");

    dai::Point3f p(1.f, 2.f, 3.f);
    REQUIRE(p.x == 1.f);

    dai::Point3fRGBA pc(1.f, 2.f, 3.f, 10, 20, 30, 200);
    REQUIRE(pc.a == 200);
}

TEST_CASE("Shared backend preserves ImageManip enum values and serialization", "[PointCloudProperties][Backend]") {
    static_assert(std::is_same_v<dai::ImageManipProperties::Backend, dai::Backend>);
    const auto backend = GENERATE(dai::Backend::CPU, dai::Backend::HW, dai::Backend::GPU, dai::Backend::AUTO);
    REQUIRE(static_cast<uint8_t>(dai::Backend::CPU) == 0);
    REQUIRE(static_cast<uint8_t>(dai::Backend::HW) == 1);
    REQUIRE(static_cast<uint8_t>(dai::Backend::GPU) == 2);
    REQUIRE(static_cast<uint8_t>(dai::Backend::AUTO) == 3);
    dai::ImageManipProperties props;
    props.backend = backend;
    dai::ImageManipProperties restored;
    dai::utility::deserialize(dai::utility::serialize(props), restored);
    REQUIRE(restored.backend == backend);
}

TEST_CASE("PointCloudProperties preserves the previous wire contract", "[PointCloudProperties][Compat][Serialization]") {
    const auto encoding = GENERATE(dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK);
    const auto method = GENERATE(
        LegacyPointCloudProperties::ComputeMethod::CPU, LegacyPointCloudProperties::ComputeMethod::CPU_MT, LegacyPointCloudProperties::ComputeMethod::GPU);
    LegacyPointCloudProperties legacy;
    dai::PointCloudProperties current;
    REQUIRE(dai::utility::serialize(legacy, encoding) == dai::utility::serialize(current, encoding));
    legacy.computeMethod = method;
    legacy.numThreads = 5;
    legacy.gpuDevice = 2;
    legacy.numFramesPool = 9;
    legacy.initialConfig.setOrganized(true);
    const auto before = dai::utility::serialize(legacy, encoding);
    REQUIRE(dai::utility::deserialize(before, current, encoding));
    REQUIRE(static_cast<std::int32_t>(current.computeMethod) == static_cast<std::int32_t>(method));
    REQUIRE(current.numThreads == 5);
    REQUIRE(current.gpuDevice == 2);
    REQUIRE(current.numFramesPool == 9);
    REQUIRE(current.initialConfig.getOrganized());
    REQUIRE(dai::utility::serialize(current, encoding) == before);
    // A previous reader must also accept data written by the new SDK.
    current.numThreads = 7;
    const auto after = dai::utility::serialize(current, encoding);
    LegacyPointCloudProperties restored;
    REQUIRE(dai::utility::deserialize(after, restored, encoding));
    REQUIRE(restored.computeMethod == method);
    REQUIRE(restored.numThreads == 7);
    REQUIRE(dai::utility::serialize(restored, encoding) == after);
}

TEST_CASE("PointCloud clips camera depth before transformation and averages occupied cells", "[PointCloud][Voxel]") {
    dai::node::PointCloud::Impl impl;
    impl.setIntrinsics(100, 100, 2, 0, 6, 1);
    impl.setExtrinsics({{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 200}, {0, 0, 0, 1}});
    impl.setDepthRange(100, 110);
    const uint16_t depth[] = {99, 100, 102, 110, 111, 0};
    const uint8_t rgb[18] = {0, 0, 0, 10, 20, 30, 20, 40, 60, 40, 80, 100};
    std::vector<dai::Point3fRGBA> points;
    const auto* raw = reinterpret_cast<const uint8_t*>(depth);
    impl.computePoints(raw, rgb, true, points);
    REQUIRE(points.size() == 6);
    REQUIRE(points[0].z == 0);
    REQUIRE(points[4].z == 0);
    REQUIRE(points[5].z == 0);
    impl.computePoints(raw, rgb, false, points);
    REQUIRE(points.size() == 3);
    dai::node::VoxelGrid grid;
    grid.reset(20);
    grid.add(points);
    grid.centroids(points);
    REQUIRE(points.size() == 2);
    REQUIRE(points[0].x == Catch::Approx(-1));
    REQUIRE(points[0].z == 300);
    REQUIRE(points[1].x == Catch::Approx(0.55));
    REQUIRE(points[1].z == 306);
    REQUIRE(points[1].r == 30);
    REQUIRE(points[1].g == 60);
    REQUIRE(points[1].b == 80);
    REQUIRE(points[1].a == 255);
    grid.reset(20);
    grid.centroids(points);
    REQUIRE(points.empty());
}

TEST_CASE("PointCloud merges streams into shared cells and keeps distant cells distinct", "[PointCloud][Voxel]") {
    dai::PointCloudConfig cfg;
    REQUIRE(cfg.getMinDistance() == 0);
    REQUIRE(cfg.getMaxDistance() == 0);
    REQUIRE(cfg.getVoxelSize() == 0);
    REQUIRE_THROWS_AS(cfg.setMinDistance(-1), std::invalid_argument);
    REQUIRE_THROWS_AS(cfg.setMaxDistance(std::numeric_limits<float>::infinity()), std::invalid_argument);
    REQUIRE_THROWS_AS(cfg.setVoxelSize(std::numeric_limits<float>::quiet_NaN()), std::invalid_argument);
    dai::node::VoxelGrid grid;
    grid.reset(1);
    std::vector<dai::Point3f> a{{0.25f, 0, 1}, {2097152, 0, 1}};
    std::vector<dai::Point3f> b{{0.75f, -0.f, 1}, {-0.1f, 0, 1}};
    grid.add(a);
    grid.add(b);
    grid.centroids(a);
    REQUIRE(a.size() == 3);
    REQUIRE(a[0].x == 0.5f);
    REQUIRE(a[1].x == 2097152);
    REQUIRE(a[2].x == -0.1f);
}

TEST_CASE("PointCloud range uses output units on the multithreaded path", "[PointCloud][Voxel]") {
    dai::node::PointCloud::Impl impl;
    impl.useCPUMT(2);
    impl.setLengthUnit(dai::LengthUnit::METER);
    impl.setIntrinsics(100, 100, 0, 0, 2, 2);
    impl.setDepthRange(0.5f, 1.f);
    const uint16_t depth[] = {499, 500, 1000, 1001};
    std::vector<dai::Point3f> points;
    impl.computePoints(reinterpret_cast<const uint8_t*>(depth), false, points);
    REQUIRE(points.size() == 2);
    REQUIRE(points[0].z == 0.5f);
    REQUIRE(points[1].z == 1.f);
}

TEST_CASE("PointCloud range includes endpoints that round differently in meters", "[PointCloud][Voxel]") {
    dai::node::PointCloud::Impl impl;
    impl.setLengthUnit(dai::LengthUnit::METER);
    impl.setIntrinsics(100, 100, 0, 0, 3, 1);
    for(uint16_t mm = 2; mm < 10000; ++mm) {
        const float bound = std::stof(std::to_string(mm) + "e-3");
        impl.setDepthRange(bound, bound);
        const uint16_t depth[] = {static_cast<uint16_t>(mm - 1), mm, static_cast<uint16_t>(mm + 1)};
        std::vector<dai::Point3f> points;
        impl.computePoints(reinterpret_cast<const uint8_t*>(depth), true, points);
        CAPTURE(mm);
        REQUIRE(points[0].z == 0);
        REQUIRE(points[1].z > 0);
        REQUIRE(points[2].z == 0);
    }
}

TEST_CASE("VoxelGrid skips points that are not finite", "[PointCloud][Voxel]") {
    const float nan = std::numeric_limits<float>::quiet_NaN();
    std::vector<dai::Point3f> points{{nan, 0, 1}, {0, nan, 1}, {0.5f, 0, 1}, {0, 0, std::numeric_limits<float>::infinity()}};
    dai::node::VoxelGrid grid;
    grid.reset(1);
    grid.add(points);
    grid.centroids(points);
    REQUIRE(points.size() == 1);
    REQUIRE(points[0].x == 0.5f);
}
