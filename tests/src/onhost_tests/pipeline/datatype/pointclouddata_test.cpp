#include "depthai/pipeline/datatype/PointCloudData.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "depthai/common/Point3f.hpp"
#include "depthai/common/Point3fRGBA.hpp"
#include "depthai/pipeline/datatype/PointCloudConfig.hpp"
#include "depthai/pipeline/node/PointCloud.hpp"
#include "pipeline/node/VoxelGrid.hpp"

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
