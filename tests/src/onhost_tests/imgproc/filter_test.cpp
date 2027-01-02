#include "imgproc/Filter.hpp"

#include <catch2/catch_all.hpp>
#include <cstring>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using dai::imgproc::MorphOp;
using dai::imgproc::MorphShape;
using golden::Case;
using golden::Plane;
using golden::Result;
using golden::Rng;

std::string size(int w, int h) {
    return std::to_string(w) + "x" + std::to_string(h);
}

template <typename T>
void fillFloat(Plane& p, std::uint64_t seed, int range) {
    Rng g(seed);
    for(int y = 0; y < p.height; ++y) {
        T* r = reinterpret_cast<T*>(p.row(y));
        for(int x = 0; x < p.width * p.channels; ++x) {
            const int kind = g.below(16);
            if(kind == 0)
                r[x] = T(0);
            else if(kind == 1)
                r[x] = -T(0);
            else if(kind == 2)
                r[x] = static_cast<T>(g.below(2000001) - 1000000) * T(1e3);
            else
                r[x] = static_cast<T>(g.below(2 * range + 1) - range) / T(7);
        }
    }
}

Plane floatInput(Elem e, int w, int h, int pad, int range, std::uint64_t seed) {
    Plane in(w, h, 1, e, pad, seed * 5 + 1);
    if(e == Elem::F64)
        fillFloat<double>(in, seed, range);
    else
        fillFloat<float>(in, seed, range);
    return in;
}

template <typename F>
Case outputCase(std::string name, int w, int h, int ch, Elem e, int pad, std::uint64_t seed, F run) {
    return {std::move(name), [=] {
                Plane out(w, h, ch, e, pad, seed * 5 + 2);
                const auto before = out.outside();
                run(out);
                Result r;
                r.add(out, before);
                return r;
            }};
}

Case gauss(int w, int h, int padIn, int padOut, std::uint64_t seed) {
    const bool smooth = w >= 640;
    const std::string name = "filter.gauss_u8/" + size(w, h) + "/pad" + std::to_string(padIn) + "-" + std::to_string(padOut) + (smooth ? "/smooth" : "/noise")
                             + "/s" + std::to_string(seed);
    return outputCase(name, w, h, 1, Elem::U8, padOut, seed, [=](Plane& out) {
        Plane in(w, h, 1, Elem::U8, padIn, seed * 5 + 1);
        if(smooth)
            golden::fillSmooth(in, seed);
        else
            golden::fillNoise(in, seed);
        dai::imgproc::gaussianBlur(in.view(), out.view());
    });
}

Case gaussRow(int w, double sigma, std::uint64_t seed) {
    const std::string name = "filter.gauss_f64/" + size(w, 1) + "/k0x1/s" + std::to_string(sigma) + "-0.000000/const/pad0/r50/s" + std::to_string(seed);
    return outputCase(name, w, 1, 1, Elem::F64, 0, seed, [=](Plane& out) {
        const Plane in = floatInput(Elem::F64, w, 1, 0, 50, seed);
        dai::imgproc::gaussianBlurRow(in.view(), out.view(), sigma);
    });
}

Case smooth121(int w, int h, int pad, std::uint64_t seed) {
    const std::string k = "/k_0.250000_0.500000_0.250000";
    const std::string name = "filter.sep_f32/" + size(w, h) + k + k + "/r101/pad" + std::to_string(pad) + "/r30/s" + std::to_string(seed);
    return outputCase(name, w, h, 1, Elem::F32, pad, seed, [=](Plane& out) {
        const Plane in = floatInput(Elem::F32, w, h, pad, 30, seed);
        dai::imgproc::smooth121(in.view(), out.view());
    });
}

Case median(Elem e, int w, int h, int k, int pad, int fill, std::uint64_t seed) {
    const int padIn = pad != 0 ? 6 : 0, padOut = pad != 0 ? 10 : 0;
    const std::string name = std::string("filter.median_") + (e == Elem::U8 ? "u8/" : "u16/") + size(w, h) + "/k" + std::to_string(k) + "/pad"
                             + std::to_string(padIn) + "-" + std::to_string(padOut) + "/f" + std::to_string(fill) + "/s" + std::to_string(seed);
    return outputCase(name, w, h, 1, e, padOut, seed, [=](Plane& out) {
        Plane in(w, h, 1, e, padIn, seed * 5 + 1);
        if(fill == 1)
            golden::fillSmooth(in, seed);
        else
            golden::fillNoise(in, seed);
        if(fill >= 2) {
            Rng g(seed + 77);
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x) {
                    const int v = fill == 2 ? g.below(4) : (g.below(4) == 0 ? 0 : g.below(e == Elem::U8 ? 256 : 8192));
                    if(e == Elem::U8)
                        in.row(y)[x] = static_cast<std::uint8_t>(v);
                    else
                        reinterpret_cast<std::uint16_t*>(in.row(y))[x] = static_cast<std::uint16_t>(v);
                }
        }
        dai::imgproc::medianBlur(in.view(), out.view(), k);
    });
}

Case pyr(Elem e, bool up, int w, int h, int dw, int dh, int pad, std::uint64_t seed) {
    const int cn = e == Elem::F32 ? 1 : 3;
    const int ow = up ? dw : (w + 1) / 2, oh = up ? dh : (h + 1) / 2;
    const std::string name = std::string("filter.pyr_") + (up ? "up_" : "down_") + (e == Elem::S16 ? "s16c3/" : "f32c1/") + size(w, h) + "/to" + size(ow, oh)
                             + "/r101/pad" + std::to_string(pad) + "/r1000/s" + std::to_string(seed);
    return outputCase(name, ow, oh, cn, e, pad, seed, [=](Plane& out) {
        Plane in(w, h, cn, e, pad, seed * 5 + 1);
        if(e == Elem::F32) {
            fillFloat<float>(in, seed, 1000);
        } else {
            Rng g(seed);
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w * cn; ++x) reinterpret_cast<std::int16_t*>(in.row(y))[x] = static_cast<std::int16_t>(g.below(2001) - 1000);
        }
        if(up)
            dai::imgproc::pyrUp(in.view(), out.view());
        else
            dai::imgproc::pyrDown(in.view(), out.view());
    });
}

Case morph(int w, int h, MorphOp op, MorphShape shape, int n, int pad, bool mask, std::uint64_t seed) {
    const int padIn = pad != 0 ? 5 : 0, padOut = pad != 0 ? 3 : 0;
    const std::string name = "filter.morph/" + size(w, h) + "/op" + std::to_string(static_cast<int>(op)) + "/shape" + std::to_string(static_cast<int>(shape))
                             + "/n" + std::to_string(n) + "/pad" + std::to_string(padIn) + "-" + std::to_string(padOut) + (mask ? "/mask" : "/noise") + "/s"
                             + std::to_string(seed);
    return outputCase(name, w, h, 1, Elem::U8, padOut, seed, [=](Plane& out) {
        Plane in(w, h, 1, Elem::U8, padIn, seed * 5 + 1);
        golden::fillNoise(in, seed);
        if(mask) {
            Rng g(seed + 9);
            const int density = 1 + g.below(7);
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x) in.row(y)[x] = g.below(8) < density ? 255 : 0;
        }
        dai::imgproc::morphologyEx(in.view(), out.view(), op, shape, n);
    });
}

Case sobel(int w, int h, int k, int pad, std::uint64_t seed) {
    const int padIn = pad != 0 ? 9 : 0, padOut = pad != 0 ? 12 : 0;
    const bool smooth = w >= 640;
    const std::string name = "filter.sobel/" + size(w, h) + "/k" + std::to_string(k) + "/m2/pad" + std::to_string(padIn) + "-" + std::to_string(padOut)
                             + (smooth ? "/smooth" : "/noise") + "/s" + std::to_string(seed);
    return outputCase(name, w, h, 1, Elem::F32, padOut, seed, [=](Plane& out) {
        Plane in(w, h, 1, Elem::U8, padIn, seed * 5 + 1);
        if(smooth)
            golden::fillSmooth(in, seed);
        else
            golden::fillNoise(in, seed);
        dai::imgproc::sobelMagnitude(in.view(), out.view(), k);
    });
}

Case box(int w, int h, int k, bool inPlace, int pad, std::uint64_t seed) {
    const std::string name = "filter.box_f32/" + size(w, h) + "/k" + std::to_string(k) + (inPlace ? "/inplace" : "") + "/repl/pad" + std::to_string(pad)
                             + "/r1000/s" + std::to_string(seed);
    return {name, [=] {
                Plane io = floatInput(Elem::F32, w, h, pad, 1000, seed);
                const auto before = io.outside();
                dai::imgproc::boxBlur(io.view(), k);
                Result r;
                r.add(io, before);
                return r;
            }};
}

std::vector<Case> cases() {
    const auto dilate = MorphOp::Dilate, open = MorphOp::Open, close = MorphOp::Close;
    const auto rect = MorphShape::Rect, ellipse = MorphShape::Ellipse;
    return {
        gauss(1, 1, 13, 7, 2),
        gauss(7, 9, 0, 0, 9),
        gauss(33, 17, 13, 7, 11),
        gauss(640, 480, 0, 0, 15),
        gaussRow(200, 3.7, 35),
        gaussRow(401, 3.0, 235),
        gaussRow(401, 0.05, 236),
        gaussRow(401, 400.0, 238),
        smooth121(1, 1, 0, 44),
        smooth121(2, 3, 0, 45),
        smooth121(12, 9, 12, 47),
        smooth121(333, 77, 0, 49),
        median(Elem::U8, 1, 1, 3, 0, 0, 50),
        median(Elem::U16, 1, 1, 5, 0, 0, 53),
        median(Elem::U8, 2, 2, 3, 0, 0, 62),
        median(Elem::U16, 2, 2, 5, 0, 0, 65),
        median(Elem::U8, 37, 17, 3, 1, 2, 70),
        median(Elem::U8, 37, 17, 5, 1, 2, 71),
        median(Elem::U16, 37, 17, 3, 1, 2, 72),
        median(Elem::U16, 37, 17, 5, 1, 2, 73),
        median(Elem::U8, 1280, 800, 3, 0, 1, 78),
        median(Elem::U16, 1280, 800, 5, 0, 3, 81),
        pyr(Elem::S16, false, 640, 480, 0, 0, 0, 127),
        pyr(Elem::F32, false, 640, 480, 0, 0, 0, 133),
        pyr(Elem::S16, true, 1, 1, 2, 2, 0, 83),
        pyr(Elem::S16, true, 17, 9, 34, 18, 8, 110),
        pyr(Elem::S16, true, 640, 480, 1280, 960, 0, 128),
        morph(1, 1, dilate, rect, 1, 0, true, 137),
        morph(64, 33, dilate, rect, 1, 1, true, 153),
        morph(640, 400, dilate, rect, 1, 0, true, 157),
        morph(6, 1, open, ellipse, 3, 0, true, 146),
        morph(7, 6, open, ellipse, 4, 0, false, 150),
        morph(64, 33, close, ellipse, 1, 1, true, 155),
        morph(640, 400, close, ellipse, 1, 0, true, 159),
        morph(30, 20, open, ellipse, 1000, 0, true, 231),
        morph(640, 400, close, ellipse, 70, 0, true, 234),
        sobel(1, 1, 3, 0, 161),
        sobel(31, 17, 1, 1, 182),
        sobel(31, 17, 3, 1, 185),
        sobel(31, 17, 5, 1, 188),
        sobel(31, 17, 7, 1, 191),
        sobel(640, 400, 3, 0, 193),
        sobel(640, 400, 9, 0, 209),
        sobel(640, 400, -1, 0, 214),
        sobel(2, 3, 0, 0, 215),
        sobel(4, 3, 11, 0, 216),
        sobel(640, 400, 11, 0, 218),
        sobel(64, 48, 31, 0, 222),
        sobel(333, 77, 21, 0, 224),
        box(1, 1, 3, false, 0, 196),
        box(7, 5, 1, false, 0, 197),
        box(9, 8, 5, false, 0, 199),
        box(40, 30, 7, true, 8, 200),
        box(20, 3, 41, false, 0, 204),
        box(300, 200, 401, true, 0, 205),
    };
}

}  // namespace

TEST_CASE("filter: kernels equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][filter]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/filter.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("filter: arguments outside the callers' forms throw with the function name", "[imgproc][filter]") {
    Plane f(8, 4, 1, Elem::F32, 0, 1), g(8, 4, 1, Elem::U8, 0, 2), g2(8, 4, 1, Elem::U8, 0, 3);
    REQUIRE_THROWS_WITH(dai::imgproc::medianBlur(f.view(), f.view(), 3), Catch::Matchers::ContainsSubstring("medianBlur"));
    REQUIRE_THROWS_WITH(dai::imgproc::boxBlur(f.view(), 4), Catch::Matchers::ContainsSubstring("boxBlur"));
    REQUIRE_THROWS_WITH(dai::imgproc::morphologyEx(g.view(), g2.view(), MorphOp::Open, MorphShape::Rect, 1 << 30),
                        Catch::Matchers::ContainsSubstring("morphologyEx"));
    REQUIRE_THROWS_WITH(dai::imgproc::morphologyEx(g.view(), g.view(), MorphOp::Dilate, MorphShape::Rect, 1), Catch::Matchers::ContainsSubstring("overlaps"));
}
