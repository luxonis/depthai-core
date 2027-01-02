#include <spdlog/spdlog.h>

#include "point_cloud_scene.hpp"

namespace {
const uint8_t* bytesOf(const uint16_t* depth) {
    return reinterpret_cast<const uint8_t*>(depth);
}
}  // namespace

TEST_CASE("each valid pixel gives the point on its ray at its depth, in row order, and no other pixel gives a point") {
    Rand r(seeds(15));
    const uint32_t threads = GENERATE(0u, 1u, 3u, 8u);
    Cloud::Impl impl;
    if(r.integer(0, 1)) impl.setLogger(std::make_shared<spdlog::logger>("silent"));
    if(threads > 0) impl.useCPUMT(threads);
    for(int round = 0; round < 3; ++round) {
        const int w = r.integer(1, 65), h = round == 0 ? r.integer(1, 7) : r.integer(1, 40);
        const Scene s(r, w, h);
        const auto unitAndScale = UNITS[r.integer(0, 4)];
        const double k = unitAndScale.second;
        const bool organized = r.integer(0, 1), posed = r.integer(0, 3) > 0, clipped = r.integer(0, 1);
        const int a = s.depth.at<uint16_t>(0, 0), b = s.depth.at<uint16_t>(s.h - 1, s.w - 1);
        const double low = clipped ? std::max(1, std::min(a, b)) : 0, high = clipped ? std::max({1, a, b}) : 65535;
        const Matx44d toCloud = posed ? scaled(pose(r, 500), k) : Matx44d::eye();
        const Matx33d m = s.cameraMatrix();
        const auto entry = [&](int row, int column) { return static_cast<float>(m(row, column)); };
        impl.setLengthUnit(unitAndScale.first);
        const auto setLens = [&] { impl.setDistortion(s.fisheye ? dai::CameraModel::Fisheye : dai::CameraModel::Perspective, s.lens); };
        const bool lensFirst = r.integer(0, 1);
        if(lensFirst) setLens();
        impl.setIntrinsics(entry(0, 0), entry(1, 1), entry(0, 2), entry(1, 2), static_cast<unsigned>(s.w), static_cast<unsigned>(s.h));
        if(!lensFirst) setLens();
        impl.setDepthRange(clipped ? static_cast<float>(low * k) : 0, clipped ? static_cast<float>(high * k) : 0);
        impl.clearExtrinsics();
        if(posed) impl.setExtrinsics(dai::matrix::toVecMatrix4x4(toMat4(toCloud)));
        const auto check = [&](auto points, auto... color) {
            impl.computePoints(s.depth.data, color..., organized, points);
            size_t i = 0;
            CHECK(s.wrongPoints(points, i, toCloud, k, organized, low, high) == 0);
            CHECK(points.size() == i);
        };
        check(std::vector<dai::Point3f>());
        check(std::vector<dai::Point3fRGBA>(), s.color.data);
    }
}

TEST_CASE("a depth limit of N millimetres in each unit takes N and not N - 1 or N + 1") {
    for(const auto& unitAndScale : UNITS) {
        const double k = unitAndScale.second;
        Cloud::Impl impl;
        impl.setLengthUnit(unitAndScale.first);
        impl.setIntrinsics(100, 100, 0, 0, 3, 1);
        std::vector<dai::Point3f> p;
        int wrong = 0;
        for(uint16_t mm = 1; mm < 65535; ++mm) {
            const uint16_t depth[] = {static_cast<uint16_t>(mm - 1), mm, static_cast<uint16_t>(mm + 1)};
            const auto limit = static_cast<float>(mm * k);
            impl.setDepthRange(limit, limit);
            impl.computePoints(bytesOf(depth), true, p);
            wrong += p[0].z != 0 || p[1].z <= 0 || p[2].z != 0;
        }
        CAPTURE(k);
        CHECK(wrong == 0);
    }
}

TEST_CASE("a pixel 2 px right of the centre with f = 100 px, k1 = 100 and depth 1000 mm is 19.283 mm right of the axis") {
    Cloud::Impl impl;
    impl.setIntrinsics(100, 100, 2, 0, 5, 1);
    impl.setDistortion(dai::CameraModel::Perspective, {100});
    const uint16_t depth[5] = {0, 0, 0, 0, 1000};
    std::vector<dai::Point3f> p;
    impl.computePoints(bytesOf(depth), false, p);
    REQUIRE(p.size() == 1);
    CHECK_THAT(p[0].x, WithinAbs(19.283, 0.001));
    CHECK(p[0].z == 1000);
}

TEST_CASE("a wrong setting is refused and changes nothing") {
    Cloud::Impl impl;
    const uint16_t depth[2] = {1000, 2000};
    const auto cloud = [&] {
        std::vector<dai::Point3f> p;
        impl.computePoints(bytesOf(depth), true, p);
        return p;
    };
    std::vector<dai::Point3f> p;
    std::vector<dai::Point3fRGBA> colored;
    CHECK_THROWS_AS(cloud(), std::runtime_error);
    CHECK_THROWS_AS(impl.computePointCloudDense(bytesOf(depth), p), std::runtime_error);
    CHECK_THROWS_AS(impl.computePointCloudDenseColored(bytesOf(depth), nullptr, colored), std::runtime_error);
    impl.setIntrinsics(100, 100, 0, 0, 2, 1);
    impl.setExtrinsics({{1, 0, 0, 5}, {0, 1, 0, 6}, {0, 0, 1, 7}, {0, 0, 0, 1}});
    const auto before = cloud();
    CHECK_THROWS_AS(impl.setIntrinsics(0, 100, 0, 0, 1, 1), std::runtime_error);
    CHECK_THROWS_AS(impl.setIntrinsics(100, 0, 0, 0, 1, 1), std::runtime_error);
    CHECK_THROWS_AS(impl.setExtrinsics({{2, 0, 0, 0}, {0, 2, 0, 0}, {0, 0, 2, 0}}), std::runtime_error);
    CHECK_THROWS_AS(impl.setExtrinsics({{2, 0, 0}, {0, 2, 0}, {0, 0, 2}, {0, 0, 0}}), std::runtime_error);
    CHECK_THROWS_AS(impl.setExtrinsics({{2, 0, 0, 0}, {0, 2, 0, 0}, {0, 0, 2, 0}, {0, 0, 0, 1}, {0, 0, 0, 1}}), std::runtime_error);
    using Model = dai::CameraModel;
    const std::pair<Model, std::string> refused[] = {
        {Model::RadialDivision, "RadialDivision"}, {Model::Equirectangular, "Equirectangular"}, {Model::Cylindrical, "Cylindrical"}};
    for(const auto& model : refused) {
        CHECK_THROWS_AS(impl.setDistortion(model.first, {0.1f}), std::invalid_argument);
        CHECK_THROWS_WITH(impl.setDistortion(model.first, {0.1f}), "PointCloud does not support distortion model: " + model.second);
    }
    CHECK(sameBytes(cloud(), before));
    CHECK(before[1].x == 25);
}
