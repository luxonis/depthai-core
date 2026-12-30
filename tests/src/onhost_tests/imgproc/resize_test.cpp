#include "imgproc/Resize.hpp"

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <random>
#include <string>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using ip::Elem;
using ip::Interp;

enum class Form { Plain, Scaled, Mask };

struct Params {
    Form form;
    Interp interp;
    Elem elem;
    int cn, sw, sh, dw, dh, pad;
    double f = 0;

    std::string name() const {
        static const char* forms[] = {"plain", "scaled", "mask"};
        const char* in = interp == Interp::Nearest ? "nearest" : interp == Interp::Linear ? "linear" : interp == Interp::Area ? "area" : "linear_exact";
        const char* el = elem == Elem::U8 ? "u8" : elem == Elem::U16 ? "u16" : "f32";
        return std::string("resize/") + forms[static_cast<int>(form)] + "/" + in + "/" + el + "c" + std::to_string(cn) + "/" + std::to_string(sw) + "x"
               + std::to_string(sh) + "-" + std::to_string(dw) + "x" + std::to_string(dh) + "/pad" + std::to_string(pad)
               + (f > 0 ? "/f" + std::to_string(f) : "");
    }
};

golden::Result run(const Params& p) {
    const int px = p.cn * static_cast<int>(ip::elemSize(p.elem));
    golden::Plane src(p.sw, p.sh, p.cn, p.form == Form::Mask ? Elem::F32 : p.elem, p.pad * px, 1);
    golden::Plane dst(p.dw, p.dh, p.cn, p.form == Form::Mask ? Elem::U8 : p.elem, p.pad * px, 2);
    golden::fillNoise(src, 3);
    if(p.form == Form::Mask) {
        golden::fillNoise(dst, 4);
        for(int y = 0; y < p.dh; ++y)
            for(int x = 0; x < p.dw; ++x) dst.row(y)[x] |= dst.row(y)[x] & 1 ? 0xff : 0;
    }
    const auto outside = dst.outside();
    ip::ResizePlan plan;
    if(p.form == Form::Scaled)
        plan.prepare(src.view().size(), p.f, p.f, p.elem, p.cn, p.interp);
    else
        plan.prepare(src.view().size(), dst.view().size(), p.form == Form::Mask ? Elem::F32 : p.elem, p.cn, p.interp);
    golden::Result r;
    if(p.form == Form::Mask) {
        ip::paintMask(plan, src.view(), dst.view(), 255, 9);
    } else if(p.form == Form::Scaled) {
        golden::Plane scaled(plan.dstSize().width, plan.dstSize().height, p.cn, p.elem, p.pad * px, 2);
        const auto outsideScaled = scaled.outside();
        ip::resize(plan, src.view(), scaled.view());
        r.add(scaled, outsideScaled);
        return r;
    } else {
        ip::resize(plan, src.view(), dst.view());
    }
    r.add(dst, outside);
    return r;
}

const std::vector<Params> cases = {
    {Form::Plain, Interp::Linear, Elem::U8, 1, 1, 1, 3, 2, 0},
    {Form::Plain, Interp::Linear, Elem::U8, 1, 37, 29, 18, 50, 5},
    {Form::Plain, Interp::Linear, Elem::U8, 2, 33, 17, 70, 40, 3},
    {Form::Plain, Interp::Linear, Elem::U8, 3, 7, 5, 3, 9, 0},
    {Form::Plain, Interp::Linear, Elem::U8, 3, 1920, 1080, 640, 640, 0},
    {Form::Plain, Interp::Linear, Elem::U8, 3, 64, 48, 32, 24, 1},
    {Form::Plain, Interp::Linear, Elem::U8, 3, 31, 17, 31, 17, 2},
    {Form::Plain, Interp::Linear, Elem::U16, 1, 1280, 800, 640, 480, 0},
    {Form::Plain, Interp::Linear, Elem::U16, 1, 40, 30, 20, 15, 3},
    {Form::Plain, Interp::Linear, Elem::U16, 1, 3, 2, 5, 7, 0},
    {Form::Plain, Interp::Area, Elem::U8, 1, 1920, 1080, 640, 360, 0},
    {Form::Plain, Interp::Area, Elem::U8, 1, 101, 77, 40, 31, 7},
    {Form::Plain, Interp::Area, Elem::U8, 2, 40, 30, 16, 12, 0},
    {Form::Plain, Interp::Area, Elem::U8, 3, 9, 6, 4, 3, 0},
    {Form::Plain, Interp::Area, Elem::U8, 1, 20, 15, 50, 40, 0},
    {Form::Plain, Interp::LinearExact, Elem::U8, 1, 1280, 720, 1067, 600, 0},
    {Form::Plain, Interp::LinearExact, Elem::U8, 1, 1, 3, 4, 2, 1},
    {Form::Plain, Interp::LinearExact, Elem::U8, 3, 800, 600, 240, 180, 2},
    {Form::Plain, Interp::LinearExact, Elem::U8, 3, 64, 48, 32, 24, 0},
    {Form::Plain, Interp::Nearest, Elem::U8, 1, 37, 29, 100, 61, 3},
    {Form::Plain, Interp::Nearest, Elem::U8, 3, 13, 7, 6, 4, 0},
    {Form::Scaled, Interp::LinearExact, Elem::U8, 3, 641, 359, 0, 0, 0, 0.31622776601683794},
    {Form::Scaled, Interp::LinearExact, Elem::U8, 1, 333, 251, 0, 0, 2, 0.5},
    {Form::Mask, Interp::Linear, Elem::F32, 1, 40, 40, 320, 270, 0},
    {Form::Mask, Interp::Linear, Elem::F32, 1, 20, 20, 20, 20, 1},
    {Form::Mask, Interp::Linear, Elem::F32, 1, 40, 40, 20, 20, 0},
};

std::vector<golden::Case> goldenCases() {
    std::vector<golden::Case> out;
    for(const auto& p : cases) out.push_back({p.name(), [p] { return run(p); }});
    return out;
}

}  // namespace

TEST_CASE("resize: the forms of the callers equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][resize]") {
    CHECK_THAT(golden::failures(goldenCases(), DAI_IMGPROC_TEST_DATA_DIR "/resize.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("resize: a mapped plan reads the source at (x + 0.5) / fx - 0.5 + ox", "[imgproc][resize]") {
    constexpr int sw = 50, sh = 40, dw = 23, dh = 31;
    constexpr double fx = 0.37, fy = 0.6, ox = 1.3, oy = -0.7;
    golden::Plane src(sw, sh, 1, Elem::F32, 0, 1), dst(dw, dh, 1, Elem::F32, 0, 2);
    for(int y = 0; y < sh; ++y)
        for(int x = 0; x < sw; ++x) reinterpret_cast<float*>(src.row(y))[x] = static_cast<float>(x + 100 * y);
    ip::ResizePlan plan;
    plan.prepare(src.view().size(), dst.view().size(), fx, fy, ox, oy, Elem::F32, 1);
    ip::resize(plan, src.view(), dst.view());
    for(int y = 0; y < dh; ++y)
        for(int x = 0; x < dw; ++x) {
            const double px = std::clamp((x + 0.5) / fx - 0.5 + ox, 0.0, sw - 1.0), py = std::clamp((y + 0.5) / fy - 0.5 + oy, 0.0, sh - 1.0);
            CAPTURE(x, y);
            CHECK(reinterpret_cast<const float*>(dst.row(y))[x] == Catch::Approx(px + 100 * py).margin(2e-3));
        }
    REQUIRE_THROWS_WITH(plan.prepare({8, 8}, {4, 4}, 0, 0.5, 0, 0, Elem::U8, 1), Catch::Matchers::ContainsSubstring("ResizePlan"));
}

TEST_CASE("resize: a mapped plan with the scale of the sizes and no start equals cv::resize", "[imgproc][resize]") {
    std::mt19937 rng(4243);
    std::uniform_int_distribution<int> size(1, 300), channels(1, 3);
    for(int i = 0; i < 200; ++i) {
        const int sw = size(rng), sh = size(rng), dw = size(rng), dh = size(rng), cn = channels(rng);
        if((sw == dw && sh == dh) || (sw == 2 * dw && sh == 2 * dh)) continue;  // Copy and the 2x box filter of cv::resize
        CAPTURE(sw, sh, dw, dh, cn);
        golden::Plane src(sw, sh, cn, Elem::U8, 0, i), plain(dw, dh, cn, Elem::U8, 0, 1), mapped(dw, dh, cn, Elem::U8, 0, 2);
        golden::fillNoise(src, i);
        ip::ResizePlan a, b;
        a.prepare(src.view().size(), plain.view().size(), Elem::U8, cn, Interp::Linear);
        b.prepare(src.view().size(), mapped.view().size(), static_cast<double>(dw) / sw, static_cast<double>(dh) / sh, 0, 0, Elem::U8, cn);
        ip::resize(a, src.view(), plain.view());
        ip::resize(b, src.view(), mapped.view());
        for(int y = 0; y < dh; ++y) REQUIRE(std::equal(plain.row(y), plain.row(y) + dw * cn, mapped.row(y)));
    }
}

TEST_CASE("resize: inputs outside the domain throw with the function name", "[imgproc][resize]") {
    ip::ResizePlan plan;
    REQUIRE_THROWS_WITH(plan.prepare({8, 8}, {4, 4}, Elem::U16, 1, Interp::Area), Catch::Matchers::ContainsSubstring("ResizePlan"));
    REQUIRE_THROWS_WITH(plan.prepare({8, 8}, {0, 4}, Elem::U8, 1, Interp::Linear), Catch::Matchers::ContainsSubstring("ResizePlan"));
    plan.prepare({8, 8}, {4, 4}, Elem::U8, 1, Interp::Linear);
    golden::Plane src(8, 8, 1, Elem::U8, 0, 1), out(4, 4, 1, Elem::U8, 0, 2), wrong(5, 4, 1, Elem::U8, 0, 3), rgb(4, 4, 3, Elem::U8, 0, 4);
    REQUIRE_NOTHROW(ip::resize(plan, src.view(), out.view()));
    REQUIRE_THROWS_WITH(ip::resize(plan, src.view(), wrong.view()), Catch::Matchers::ContainsSubstring("resize"));
    REQUIRE_THROWS_WITH(ip::resize(plan, src.view(), rgb.view()), Catch::Matchers::ContainsSubstring("resize"));
    REQUIRE_THROWS_WITH(ip::resize(ip::ResizePlan(), src.view(), out.view()), Catch::Matchers::ContainsSubstring("resize"));
    REQUIRE_THROWS_WITH(ip::resize(plan, src.view(), ip::ImageView::wrap(src.row(0) + 2, 30, 4, 4, 8, Elem::U8, 1)),
                        Catch::Matchers::ContainsSubstring("resize"));
}
