#include "imgproc/Points.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "depthai/common/ImgTransformations.hpp"
#include "golden.hpp"
#include "imgproc/Runtime.hpp"
#include "pipeline/utilities/Alignment/PointRemap.hpp"

namespace {

using dai::CameraModel;
using dai::ImgTransformation;
using dai::imgproc::Elem;
using Matrix = std::array<std::array<float, 3>, 3>;

const Matrix depthIntrinsics{{{400, 0, 320.5f}, {0, 401, 199.5f}, {0, 0, 1}}};
const Matrix colorIntrinsics{{{1012.5f, 0.3f, 655.1f}, {0, 1011.7f, 377.9f}, {0, 0, 1}}};
const Matrix panoramaIntrinsics{{{1280 / 6.2831853f, 0, 640}, {0, 800 / 3.1415926f, 400}, {0, 0, 1}}};
const std::vector<float> d14{-0.3f, 0.1f, 0.0012f, -0.0007f, -0.02f, 0.01f, 0.002f, -0.003f, 0.001f, -0.0004f, 0.0006f, 0.0002f, 0, 0};
const std::vector<float> d14Tilted{-0.3f, 0.1f, 0.0012f, -0.0007f, -0.02f, 0.01f, 0.002f, -0.003f, 0.001f, -0.0004f, 0.0006f, 0.0002f, 0.012f, -0.009f};
const std::vector<float> d14Overflow{3e38f, 0.1f, 0.0012f, -0.0007f, -0.02f, 0.01f, 0.002f, -0.003f, 0.001f, -0.0004f, 0.0006f, 0.0002f, -0.0f, 0.0f};
const std::vector<float> d14NaN{
    -0.3f, std::numeric_limits<float>::quiet_NaN(), 0.0012f, -0.0007f, -0.02f, 0.01f, 0.002f, -0.003f, 0.001f, -0.0004f, 0.0006f, 0.0002f, 0.0f, -0.0f};
const std::vector<float> d8Rational{1.9f, -3.1f, 0.0007f, 0.0004f, 4.4f, 1.8f, -2.7f, 4.2f};
const std::vector<float> fisheye{-0.012f, 0.004f, -0.0021f, 0.0003f};

dai::Extrinsics extrinsics(bool rotated) {
    dai::Extrinsics e;
    e.rotationMatrix = rotated ? std::vector<std::vector<float>>{{0.9998f, -0.0174f, 0.0087f}, {0.0175f, 0.9998f, -0.0052f}, {-0.0086f, 0.0053f, 0.9999f}}
                               : std::vector<std::vector<float>>{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    e.translation = {rotated ? 7.5f : -3.75f, 0.1f, 0};
    e.toCameraSocket = dai::CameraBoardSocket::CAM_A;
    return e;
}

ImgTransformation depth() {
    return ImgTransformation(640, 400, depthIntrinsics, CameraModel::Perspective, {}, extrinsics(false));
}

ImgTransformation color(CameraModel model, const std::vector<float>& coefficients) {
    ImgTransformation t(1280,
                        800,
                        model == CameraModel::Equirectangular || model == CameraModel::Cylindrical ? panoramaIntrinsics : colorIntrinsics,
                        model,
                        coefficients,
                        extrinsics(true));
    t.addCrop(160, 0, 960, 800).addScale(640.0f / 960, 640.0f / 800);
    return t;
}

std::vector<float> grid(int width, int height, float sx, float sy, bool normalized) {
    std::vector<float> xy(2 * static_cast<std::size_t>(width) * height);
    for(int y = 0; y < height; ++y)
        for(int x = 0; x < width; ++x) {
            const auto i = 2 * (static_cast<std::size_t>(y) * width + x);
            xy[i] = normalized ? (x + 0.5f) / width : -0.1f * sx + 1.2f * sx * x / std::max(1, width - 1);
            xy[i + 1] = normalized ? (y + 0.5f) / height : -0.1f * sy + 1.2f * sy * y / std::max(1, height - 1);
        }
    if(xy.size() >= 8) {
        xy[2] = std::numeric_limits<float>::quiet_NaN();
        xy[5] = std::numeric_limits<float>::infinity();
        xy[6] = -0.0f;
    }
    return xy;
}

golden::Result cloud(
    int width, int height, bool color, bool transform, bool organized, std::uint32_t minDepth, std::uint32_t maxDepth, float scale, bool raysRepeat = false) {
    golden::Rng g(static_cast<std::uint64_t>(width * 131 + height));
    std::vector<std::uint8_t> depth(2 * static_cast<std::size_t>(width) * height + 1), colors(3 * static_cast<std::size_t>(width) * height);
    for(std::size_t i = 0; i + 1 < depth.size(); i += 2) {
        const int k = g.below(10);
        const auto d = static_cast<std::uint16_t>(k == 0 ? 0 : k == 1 ? 65535 - g.below(3) : k == 2 ? minDepth + g.below(3) - 1 : 1 + g.below(9000));
        std::memcpy(&depth[i + 1], &d, 2);
    }
    for(auto& c : colors) c = static_cast<std::uint8_t>(g.next());
    std::vector<float> rays(3 * static_cast<std::size_t>(width) * height);
    for(int y = 0; y < height; ++y)
        for(int x = 0; x < width; ++x) {
            const auto i = 3 * (static_cast<std::size_t>(y) * width + x);
            rays[i] = (x - 0.4f * width) / 400.5f;
            rays[i + 1] = (y - 0.6f * height) / 401.25f;
            rays[i + 2] = std::numeric_limits<float>::quiet_NaN();
            if(raysRepeat && y > 0) rays[i] = std::numeric_limits<float>::quiet_NaN();
            if(raysRepeat && x > 0) rays[i + 1] = std::numeric_limits<float>::quiet_NaN();
        }
    const float e[12] = {0.99f, 0.1f, 0.01f, 0.1f, -0.1f, 0.99f, 0, -7.5f, 0, -0.01f, 1, 0.1f};
    const auto count = static_cast<std::size_t>(width) * height;
    const auto depthView = dai::imgproc::ConstImageView::wrap(depth.data() + 1, 2 * count, 2 * width, height, 2 * width, Elem::U8, 1);
    const auto rayView = dai::imgproc::ConstImageView::wrap(rays.data(), rays.size() * sizeof(float), width, height, 12 * width, Elem::F32, 3);
    const auto colorView = dai::imgproc::ConstImageView::wrap(colors.data(), colors.size(), width, height, 3 * width, Elem::U8, 3);
    std::vector<float> out((color ? 4 : 3) * count + 8, -1.0f);
    const auto n = dai::imgproc::pointCloud(
        depthView, rayView, color ? &colorView : nullptr, transform ? e : nullptr, scale, minDepth, maxDepth, organized, raysRepeat, out.data());
    golden::Result r;
    r.add(&n, sizeof n);
    r.add(out.data(), n * (color ? 4 : 3) * sizeof(float), Elem::F32);
    return r;
}

golden::Result bounds(std::size_t count, bool color, std::size_t rest, int firstNan, std::uint64_t seed) {
    golden::Rng g(seed);
    const std::size_t pointBytes = color ? 16 : 12;
    std::vector<std::uint8_t> data(count * pointBytes + rest);
    for(auto& b : data) b = static_cast<std::uint8_t>(g.next());
    for(std::size_t i = 0; i < count; ++i)
        for(int c = 0; c < 3; ++c) {
            const int k = g.below(50);
            float v = k == 0                  ? std::numeric_limits<float>::quiet_NaN()
                      : k == 1 && count < 100 ? std::numeric_limits<float>::infinity() * (g.below(2) ? 1.0f : -1.0f)
                                              : static_cast<float>(g.below(2000001) - 1000000) / 64.0f;
            if(v == 0.0f) v = 0.5f;
            if(i == 0 && c == firstNan) v = std::numeric_limits<float>::quiet_NaN();
            std::memcpy(&data[i * pointBytes + 4 * c], &v, sizeof v);
        }
    const auto b = dai::imgproc::pointBounds(data.data(), data.size(), pointBytes);
    golden::Result r;
    r.add(b.data(), sizeof b, Elem::F32);
    return r;
}

const std::vector<golden::Case> cases = {
    {"points/bounds/empty", [] { return bounds(0, false, 11, -1, 1); }},
    {"points/bounds/1", [] { return bounds(1, false, 0, -1, 2); }},
    {"points/bounds/13-first-y-nan", [] { return bounds(13, false, 5, 1, 4); }},
    {"points/bounds/color/7-rest", [] { return bounds(7, true, 15, -1, 5); }},
    {"points/bounds/color/2-first-z-nan", [] { return bounds(2, true, 0, 2, 6); }},
    {"points/bounds/color/4099", [] { return bounds(4099, true, 3, -1, 8); }},
    {"points/cloud/organized/37x5", [] { return cloud(37, 5, false, false, true, 0, 65535, 0.001f); }},
    {"points/cloud/sparse/transform/129x3", [] { return cloud(129, 3, false, true, false, 350, 6000, 0.1f); }},
    {"points/cloud/color/organized/transform/65x2", [] { return cloud(65, 2, true, true, true, 100, 65535, 1.0f); }},
    {"points/cloud/color/sparse/1x1", [] { return cloud(1, 1, true, false, false, 0, 65535, 0.03937f); }},
    {"points/cloud/sparse/no_valid/7x1", [] { return cloud(7, 1, false, true, false, 65536, 65535, 0.001f); }},
    {"points/cloud/organized/transform/16x2", [] { return cloud(16, 2, false, true, true, 0, 65535, 0.001f); }},
    {"points/cloud/color/organized/9x3", [] { return cloud(9, 3, true, false, true, 200, 8000, -0.01f); }},
    {"points/cloud/color/sparse/transform/71x4", [] { return cloud(71, 4, true, true, false, 0, 65535, 0.001f); }},
    {"points/cloud/sparse/23x3", [] { return cloud(23, 3, false, false, false, 1, 9000, 0.5f); }},
};

// x86-64 builds the library without fused multiply-add, other CPUs can fuse it in the C++ mapping: there the last bits can differ
bool same(float kernel, float cpp) {
#if defined(__x86_64__) || defined(_M_X64)
    return std::memcmp(&kernel, &cpp, sizeof(float)) == 0;
#else
    if(std::isnan(kernel) || std::isnan(cpp) || std::isinf(kernel) || std::isinf(cpp))
        return std::isnan(kernel) == std::isnan(cpp) && (std::isnan(cpp) || kernel == cpp);
    return std::abs(kernel - cpp) <= 1e-3f * std::max(1.0f, std::abs(cpp));
#endif
}

std::vector<std::pair<ImgTransformation, ImgTransformation>> pairs() {
    std::vector<ImgTransformation> all = {depth(),
                                          color(CameraModel::Perspective, {}),
                                          color(CameraModel::Perspective, d14),
                                          color(CameraModel::Perspective, d14Tilted),
                                          color(CameraModel::Perspective, d14Overflow),
                                          color(CameraModel::Perspective, d14NaN),
                                          color(CameraModel::Perspective, d8Rational),
                                          color(CameraModel::Fisheye, fisheye),
                                          color(CameraModel::Equirectangular, {}),
                                          color(CameraModel::Cylindrical, {}),
                                          ImgTransformation(depth()).addRotation(30, dai::Point2f(320, 200, false))};
    std::vector<std::pair<ImgTransformation, ImgTransformation>> out;
    for(const auto& a : all)
        for(const auto& b : all) out.emplace_back(a, b);
    return out;
}

}  // namespace

TEST_CASE("points: the point clouds equal the recorded hashes", "[imgproc][points]") {
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/points.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("points: with rays that repeat, one x per column and one y per row give the same cloud", "[imgproc][points]") {
    const bool color = GENERATE(false, true), transform = GENERATE(false, true), organized = GENERATE(false, true);
    for(int level = 0; level <= static_cast<int>(dai::imgproc::SimdLevel::Avx512); ++level) {
        if(static_cast<int>(dai::imgproc::setSimdCap(static_cast<dai::imgproc::SimdLevel>(level))) != level) break;
        for(const int width : {1, 7, 16, 131}) {
            const auto own = cloud(width, 5, color, transform, organized, 0, 65535, 0.001f, false);
            CHECK(own.bytes == cloud(width, 5, color, transform, organized, 0, 65535, 0.001f, true).bytes);
        }
    }
    dai::imgproc::setSimdCap(dai::imgproc::SimdLevel::Avx512);
}

TEST_CASE("points: a batch gives the points of remapPointTo for each camera model pair", "[imgproc][points]") {
    for(int level = 0; level <= static_cast<int>(dai::imgproc::SimdLevel::Avx512); ++level) {
        if(static_cast<int>(dai::imgproc::setSimdCap(static_cast<dai::imgproc::SimdLevel>(level))) != level) break;
        for(const auto& [from, to] : pairs()) {
            for(const bool normalized : {false, true}) {
                const auto size = from.getSize();
                const auto xy = grid(37, 3, static_cast<float>(size.first), static_cast<float>(size.second), normalized);
                std::vector<float> out(xy.size());
                dai::impl::PointRemap(from, to).map(xy.data(), out.data(), xy.size() / 2, normalized);
                std::size_t different = 0;
                for(std::size_t i = 0; i < xy.size(); i += 2) {
                    const auto p = from.remapPointTo(to, dai::Point2f(xy[i], xy[i + 1], normalized));
                    different += !same(out[i], p.x) || !same(out[i + 1], p.y);
                }
                INFO("SIMD level " << level << ", from " << dai::toString(from.getDistortionModel()) << " to " << dai::toString(to.getDistortionModel()));
                CHECK(different == 0);
            }
        }
    }
    dai::imgproc::setSimdCap(dai::imgproc::SimdLevel::Avx512);
}

TEST_CASE("points: a point that divides by about zero throws like remapPointTo", "[imgproc][points]") {
    const auto warped = ImgTransformation(depth()).addTransformation(Matrix{{{1, 0, 0}, {0, 1, 0}, {-0.001f, 0, 1}}});
    const std::vector<float> xy{10, 10, -1000, 20};
    std::vector<float> out(xy.size());
    REQUIRE_THROWS_WITH(dai::impl::PointRemap(warped, depth()).map(xy.data(), out.data(), 2, false), "Cannot dehomogenize point with z close to zero.");
    REQUIRE_THROWS_WITH(warped.remapPointTo(depth(), dai::Point2f(-1000, 20, false)), "Cannot dehomogenize point with z close to zero.");
    const auto radial = ImgTransformation(640, 400, depthIntrinsics, CameraModel::RadialDivision, {-0.2f});
    REQUIRE_THROWS_AS(radial.remapPointTo(depth(), dai::Point2f(10, 10, false)), std::invalid_argument);
}
