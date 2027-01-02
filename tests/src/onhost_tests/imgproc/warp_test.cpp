#include "imgproc/Warp.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "golden.hpp"
#include "imgproc/Calib.hpp"
#include "imgproc/Remap.hpp"

namespace {

namespace ip = dai::imgproc;
using ip::Elem;

enum class Form { Affine, AffineMap, PerspectiveMap };

struct Params {
    Form form;
    Elem elem;
    int cn, sw, sh, dw, dh, planes;
    std::array<double, 9> m;

    std::string name() const {
        static const char* forms[] = {"affine", "affine_map", "perspective_map"};
        char matrix[160];
        std::snprintf(matrix, sizeof matrix, "%g,%g,%g,%g,%g,%g,%g,%g,%g", m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8]);
        return std::string("warp/") + forms[static_cast<int>(form)] + "/" + (elem == Elem::U8 ? "u8" : "u16") + "c" + std::to_string(cn) + "/"
               + std::to_string(sw) + "x" + std::to_string(sh) + "-" + std::to_string(dw) + "x" + std::to_string(dh) + "/p" + std::to_string(planes) + "/"
               + matrix;
    }
};

golden::Result run(const Params& p) {
    std::vector<std::unique_ptr<golden::Plane>> src, dst;
    std::vector<std::vector<std::uint8_t>> outside;
    std::vector<ip::GatherPlane> planes;
    for(int i = 0; i < p.planes; ++i) {
        src.push_back(std::make_unique<golden::Plane>(p.sw, p.sh, p.cn, p.elem, 4 * i, 10 + i));
        dst.push_back(std::make_unique<golden::Plane>(p.dw, p.dh, p.cn, p.elem, 2 * i, 20 + i));
        golden::fillSmooth(*src.back(), 30 + i);
        outside.push_back(dst.back()->outside());
        planes.push_back({src.back()->view(), dst.back()->view(), {7.0 + i, 200, 33, 0}});
    }
    const ip::Affine a{p.m[0], p.m[1], p.m[2], p.m[3], p.m[4], p.m[5]};
    if(p.form == Form::Affine) {
        ip::warpAffine(planes.data(), planes.size(), a);
    } else {
        const auto map = p.form == Form::AffineMap ? ip::warpAffineMap({p.dw, p.dh}, a) : ip::warpPerspectiveMap({p.dw, p.dh}, ip::Mat3(p.m));
        for(const auto& w : planes) ip::remapLinear(w.src, w.dst, map.view(), ip::Border::Constant, w.border);
    }
    golden::Result r;
    for(int i = 0; i < p.planes; ++i) r.add(*dst[i], outside[i]);
    return r;
}

constexpr std::array<double, 9> rotate{0.9, -0.3, 5.5, 0.25, 0.95, -3.25, 0, 0, 1};
constexpr std::array<double, 9> scale{1.7, 0, -2.3, 0, 0.6, 4.1, 0, 0, 1};
constexpr std::array<double, 9> flip{-1.3, 0, 60.5, 0, 1.1, -0.75, 0, 0, 1};
constexpr std::array<double, 9> resize{0.3333333432674408, 0, -0.3333333432674408, 0, 0.3333333432674408, -0.3333333432674408, 0, 0, 1};
constexpr std::array<double, 9> perspective{0.9, 0.05, 3, -0.04, 1.1, 2, 2e-4, -3e-4, 1.02};

const std::vector<Params> cases = {
    {Form::Affine, Elem::U16, 1, 53, 37, 47, 41, 2, scale},
    {Form::Affine, Elem::U8, 1, 35, 29, 97, 61, 2, scale},
    {Form::Affine, Elem::U8, 2, 35, 29, 97, 61, 1, flip},
    {Form::Affine, Elem::U8, 3, 1920, 1080, 640, 360, 1, resize},
    {Form::Affine, Elem::U8, 3, 1, 1, 3, 2, 1, scale},
    {Form::AffineMap, Elem::U8, 3, 61, 45, 70, 39, 1, rotate},
    {Form::PerspectiveMap, Elem::U8, 1, 61, 45, 70, 39, 1, perspective},
    {Form::PerspectiveMap, Elem::U16, 1, 640, 480, 640, 480, 1, perspective},
};

std::vector<golden::Case> goldenCases() {
    std::vector<golden::Case> out;
    for(const auto& p : cases) out.push_back({p.name(), [p] { return run(p); }});
    return out;
}

}  // namespace

TEST_CASE("warp: warpAffine and the cached maps equal the recorded hashes at each SIMD level", "[imgproc][warp]") {
    CHECK_THAT(golden::failures(goldenCases(), DAI_IMGPROC_TEST_DATA_DIR "/warp.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("warp: warpAffine of a rotation gives the bytes of its map and remapLinear", "[imgproc][warp]") {
    const auto elem = GENERATE(Elem::U8, Elem::U16);
    const int cn = elem == Elem::U8 ? GENERATE(1, 2, 3) : 1;
    const auto size = GENERATE(std::array<int, 2>{70, 39}, std::array<int, 2>{600, 300});
    Params p{Form::Affine, elem, cn, 61, 45, size[0], size[1], 2, rotate};
    const auto direct = run(p);
    p.form = Form::AffineMap;
    const auto mapped = run(p);
    CHECK(direct.bytes == mapped.bytes);
    CHECK_FALSE(direct.outsideChanged);
}

TEST_CASE("warp: mixed planes and a size above 32766 throw", "[imgproc][warp]") {
    golden::Plane src(16, 8, 1, Elem::U8, 0, 1), dst(10, 6, 1, Elem::U8, 0, 2), other(11, 6, 1, Elem::U8, 0, 3);
    const ip::Affine m{1, 0, 0, 0, 1, 0};
    const ip::GatherPlane planes[] = {{src.view(), dst.view(), {}}, {src.view(), other.view(), {}}};
    REQUIRE_NOTHROW(ip::warpAffine(planes, 1, m));
    REQUIRE_THROWS_WITH(ip::warpAffine(planes, 2, m), Catch::Matchers::ContainsSubstring("warpAffine"));
    REQUIRE_THROWS_WITH(ip::warpAffineMap({40000, 1}, m), Catch::Matchers::ContainsSubstring("warpAffineMap"));
}

namespace {

double sample(const golden::Plane& p, double x, double y, int c) {
    const int x0 = static_cast<int>(std::floor(x)), y0 = static_cast<int>(std::floor(y));
    const double fx = x - x0, fy = y - y0;
    const auto at = [&](int xx, int yy) {
        const auto* row = p.row(yy);
        return p.elem == Elem::U16 ? static_cast<double>(reinterpret_cast<const std::uint16_t*>(row)[xx * p.channels + c])
                                   : static_cast<double>(row[xx * p.channels + c]);
    };
    return (at(x0, y0) * (1 - fx) + at(x0 + 1, y0) * fx) * (1 - fy) + (at(x0, y0 + 1) * (1 - fx) + at(x0 + 1, y0 + 1) * fx) * fy;
}

void fillScene(golden::Plane& p, bool ramp) {
    for(int y = 0; y < p.height; ++y)
        for(int x = 0; x < p.width; ++x)
            for(int c = 0; c < p.channels; ++c) {
                const double v = ramp ? (256.0 * x + 100.0 * y) * 160 / p.width
                                      : 128 + 50 * std::sin(0.21 * x + 0.9 * c) + 30 * std::cos(0.17 * y - 0.13 * x) + (x > p.width / 3 + y / 4 ? 70 : -40);
                if(p.elem == Elem::U16)
                    reinterpret_cast<std::uint16_t*>(p.row(y))[x * p.channels + c] = static_cast<std::uint16_t>(std::lround(v));
                else
                    p.row(y)[x * p.channels + c] = static_cast<std::uint8_t>(std::clamp<long>(std::lround(v), 0, 255));
            }
}

struct Error {
    double largest = 0, sum = 0;
    long count = 0;
};

Error compare(const golden::Plane& src, const golden::Plane& dst, const std::function<std::array<double, 2>(int, int)>& at) {
    Error e;
    for(int y = 0; y < dst.height; ++y)
        for(int x = 0; x < dst.width; ++x) {
            const auto p = at(x, y);
            if(!(p[0] >= 0 && p[1] >= 0 && p[0] < src.width - 1 && p[1] < src.height - 1)) continue;
            for(int c = 0; c < dst.channels; ++c) {
                const auto* row = dst.row(y);
                const double out = dst.elem == Elem::U16 ? reinterpret_cast<const std::uint16_t*>(row)[x * dst.channels + c] : row[x * dst.channels + c];
                const double d = out - sample(src, p[0], p[1], c);
                e.largest = std::max(e.largest, std::abs(d));
                e.sum += d;
                ++e.count;
            }
        }
    return e;
}

}  // namespace

TEST_CASE("warp: rotations, scales, four-point warps and undistortion stay within 1.2 levels of exact bilinear and do not shift", "[imgproc][warp]") {
    const auto elem = GENERATE(Elem::U8, Elem::U16);
    const int cn = elem == Elem::U8 ? GENERATE(1, 3) : 1;
    const bool ramp = elem == Elem::U16;
    golden::Plane src(160, 120, cn, elem, 4, 1), large(640, 400, cn, elem, 4, 1);
    fillScene(src, ramp);
    fillScene(large, ramp);
    golden::Rng g(17);
    const auto between = [&](double lo, double hi) { return lo + (hi - lo) * g.below(10001) / 10000.0; };
    double largest = 0, sum = 0;
    long count = 0;
    for(int k = 0; k < 16; ++k) {
        const bool lens = k % 4 == 3;
        const golden::Plane& from = lens ? large : src;
        golden::Plane dst = lens ? golden::Plane(600, 380, cn, elem, 2, 2) : golden::Plane(150, 110, cn, elem, 2, 2);
        std::function<std::array<double, 2>(int, int)> at;
        const double angle = between(-3.2, 3.2), zoom = between(0.5, 2.0);
        const ip::Affine a{
            zoom * std::cos(angle), -zoom * std::sin(angle), between(-40, 120), zoom * std::sin(angle), zoom * std::cos(angle), between(-40, 90)};
        if(k % 4 == 0) {
            const ip::GatherPlane plane{src.view(), dst.view(), {}};
            ip::warpAffine(&plane, 1, a);
        } else if(k % 4 == 1) {
            ip::remapLinear(src.view(), dst.view(), ip::warpAffineMap({dst.width, dst.height}, a).view());
        }
        if(k % 4 < 2) {
            const double det = a[0] * a[4] - a[1] * a[3];
            at = [a, det](int x, int y) {
                const double u = x - a[2], v = y - a[5];
                return std::array<double, 2>{(a[4] * u - a[1] * v) / det, (a[0] * v - a[3] * u) / det};
            };
        } else if(k % 4 == 2) {
            const ip::Quad from{{{0, 0}, {149, 0}, {149, 109}, {0, 109}}};
            ip::Quad to = from;
            for(auto& p : to) p = {p[0] + static_cast<float>(between(-25, 25)), p[1] + static_cast<float>(between(-25, 25))};
            const auto h = ip::getPerspectiveTransform(to, from);
            ip::remapLinear(src.view(), dst.view(), ip::warpPerspectiveMap({dst.width, dst.height}, h).view());
            ip::Mat3 inv;
            REQUIRE(h.invert(inv));
            at = [inv](int x, int y) {
                const double w = inv(2, 0) * x + inv(2, 1) * y + inv(2, 2);
                return std::array<double, 2>{(inv(0, 0) * x + inv(0, 1) * y + inv(0, 2)) / w, (inv(1, 0) * x + inv(1, 1) * y + inv(1, 2)) / w};
            };
        } else {
            const double f = between(350, 500);
            const ip::UndistortParams params{ip::Mat3(std::array<double, 9>{f, 0, 320, 0, f, 200, 0, 0, 1}),
                                             {between(-0.3, 0.05), between(-0.05, 0.05), 0, 0, between(-0.02, 0.02)},
                                             {},
                                             {f, 0, 300, 0, f, 190, 0, 0, 1}};
            auto mx = std::make_shared<golden::Plane>(dst.width, dst.height, 1, Elem::F32, 0, 3),
                 my = std::make_shared<golden::Plane>(dst.width, dst.height, 1, Elem::F32, 0, 4);
            ip::FixedMap exact({dst.width, dst.height}), fitted({dst.width, dst.height});
            ip::initUndistortRectifyMap(params, {mx->view(), my->view(), exact.xy(), exact.frac()});
            ip::initUndistortRectifyMap(params, {{}, {}, fitted.xy(), fitted.frac()});
            for(int y = 0; y < dst.height; ++y) {
                REQUIRE(std::equal(exact.xy().row<std::int16_t>(y), exact.xy().row<std::int16_t>(y) + 2 * dst.width, fitted.xy().row<std::int16_t>(y)));
                REQUIRE(std::equal(exact.frac().row<std::uint16_t>(y), exact.frac().row<std::uint16_t>(y) + dst.width, fitted.frac().row<std::uint16_t>(y)));
            }
            ip::remapLinear(from.view(), dst.view(), fitted.view());
            at = [mx, my](int x, int y) {
                return std::array<double, 2>{reinterpret_cast<const float*>(mx->row(y))[x], reinterpret_cast<const float*>(my->row(y))[x]};
            };
        }
        const auto e = compare(from, dst, at);
        largest = std::max(largest, e.largest);
        sum += e.sum;
        count += e.count;
    }
    INFO("largest error " << largest << ", mean " << sum / static_cast<double>(count) << ", " << count << " values");
    REQUIRE(count > 50000 * cn);
    CHECK(largest <= (ramp ? 1.2 * 257 : 1.2));
    CHECK(std::abs(sum / static_cast<double>(count)) < (ramp ? 0.5 : 0.02));
}
