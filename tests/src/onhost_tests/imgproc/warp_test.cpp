#include "imgproc/Warp.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <memory>
#include <string>
#include <vector>

#include "golden.hpp"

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

TEST_CASE("warp: warpAffine and the cached maps equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][warp]") {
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
