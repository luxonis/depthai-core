#include "imgproc/Convert.hpp"

#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using golden::Plane;

const char* elemName(Elem e) {
    static const char* names[] = {"u8", "s8", "u16", "s16", "f16", "s32", "f32", "f64"};
    return names[static_cast<int>(e)];
}

Plane input(int w, int h, int ch, Elem e, int pad, std::uint64_t seed) {
    Plane p(w, h, ch, e, pad, seed * 7 + 1);
    golden::fillNoise(p, seed);
    golden::Rng g(seed + 1);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w * ch; ++x) {
            const int k = g.below(64);
            const double v = k == 0 ? std::nan("") : k == 1 ? HUGE_VAL : k == 2 ? -0.0 : (g.below(4096) - 1024) * 0.125;
            if(e == Elem::F32) {
                const float f = static_cast<float>(v);
                std::memcpy(p.row(y) + 4 * x, &f, 4);
            } else if(e == Elem::F64) {
                std::memcpy(p.row(y) + 8 * x, &v, 8);
            }
        }
    return p;
}

struct Form {
    Elem src, dst;
    int ch;
    double alpha, beta;
    bool reverse;
    int w, h;
};

std::vector<golden::Case> cases() {
    const Form forms[] = {
        {Elem::U8, Elem::U8, 3, 1, 0, false, 67, 3},          {Elem::S8, Elem::U8, 1, 1, 0, false, 67, 3},
        {Elem::U16, Elem::U8, 3, 1, 0, false, 67, 3},         {Elem::S16, Elem::U8, 1, 1, 0, false, 67, 3},
        {Elem::F16, Elem::U8, 1, 1, 0, false, 67, 3},         {Elem::S32, Elem::U8, 1, 1, 0, false, 67, 3},
        {Elem::F32, Elem::U8, 3, 1, 0, false, 67, 3},         {Elem::F64, Elem::U8, 1, 1, 0, false, 67, 3},
        {Elem::U8, Elem::U16, 1, 1, 0, false, 67, 3},         {Elem::S16, Elem::U16, 1, 1, 0, false, 67, 3},
        {Elem::F32, Elem::U16, 1, 1, 0, false, 67, 3},        {Elem::U8, Elem::F16, 3, 1, 0, false, 67, 3},
        {Elem::F32, Elem::F16, 1, 1, 0, false, 67, 3},        {Elem::F64, Elem::F16, 1, 1, 0, false, 67, 3},
        {Elem::U16, Elem::S32, 1, 1, 0, false, 67, 3},        {Elem::F64, Elem::S32, 1, 1, 0, false, 67, 3},
        {Elem::F16, Elem::F32, 1, 1, 0, false, 67, 3},        {Elem::F64, Elem::F32, 1, 1, 0, false, 67, 3},
        {Elem::U8, Elem::U8, 3, 1, 0, true, 67, 3},           {Elem::U16, Elem::U16, 3, 1, 0, true, 67, 3},
        {Elem::F16, Elem::F16, 3, 1, 0, true, 67, 3},         {Elem::F32, Elem::F16, 3, 1, 0, true, 67, 3},
        {Elem::F16, Elem::U8, 3, 1, 0, true, 67, 3},          {Elem::U8, Elem::F32, 1, 1.0 / 255, 0, false, 67, 3},
        {Elem::U16, Elem::F32, 1, 1.0 / 16, 0, false, 67, 3}, {Elem::F32, Elem::F32, 1, 0.5, 0, false, 67, 3},
        {Elem::F32, Elem::U8, 1, 255, 0, false, 67, 3},       {Elem::F32, Elem::U8, 3, 1.0 / 255, 0, false, 67, 3},
        {Elem::F32, Elem::U16, 1, 16, 0, false, 67, 3},       {Elem::U8, Elem::U8, 1, 0.75, 63.75, false, 256, 1},
        {Elem::U8, Elem::F32, 1, 1.0 / 255, 0, false, 1, 1},  {Elem::F32, Elem::U8, 1, 255, 0, false, 2, 2},
        {Elem::F16, Elem::F32, 1, 1, 0, false, 31, 2},        {Elem::U16, Elem::U8, 1, 1, 0, false, 65, 2},
        {Elem::U8, Elem::U8, 3, 1, 0, true, 1280, 720},       {Elem::F32, Elem::U8, 1, 1, 0, false, 1280, 720},
    };
    std::vector<golden::Case> out;
    std::uint64_t seed = 1;
    for(const auto& f : forms) {
        const int pad = static_cast<int>(seed % 3) * 8;
        char ab[64];
        std::snprintf(ab, sizeof ab, "%.17g,%.17g", f.alpha, f.beta);
        const std::string name = std::string("convert.g/") + elemName(f.src) + "-" + elemName(f.dst) + "c" + std::to_string(f.ch) + (f.reverse ? "-rev/" : "/")
                                 + ab + "/" + std::to_string(f.w) + "x" + std::to_string(f.h) + "/pad" + std::to_string(pad) + "/s" + std::to_string(seed);
        out.push_back({name, [f, pad, seed] {
                           const Plane in = input(f.w, f.h, f.ch, f.src, pad, seed);
                           Plane o(f.w, f.h, f.ch, f.dst, 16 - pad, seed * 7 + 2);
                           const auto before = o.outside();
                           dai::imgproc::convertScale(
                               in.view(), o.view(), f.alpha, f.beta, f.reverse ? dai::imgproc::ChannelSwap::Reverse : dai::imgproc::ChannelSwap::None);
                           golden::Result r;
                           r.add(o, before);
                           return r;
                       }});
        ++seed;
    }
    return out;
}

}  // namespace

TEST_CASE("convert: convertScale equals the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][convert]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/convert.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("convert: forms without a caller throw with the function name", "[imgproc][convert]") {
    using Catch::Matchers::ContainsSubstring;
    using dai::imgproc::ChannelSwap;
    Plane f(8, 2, 1, Elem::F32, 0, 1), u16(8, 2, 1, Elem::U16, 0, 2), narrow(7, 2, 1, Elem::U16, 0, 3), s16(8, 2, 1, Elem::S16, 0, 4);
    Plane f64(8, 2, 1, Elem::F64, 0, 5), s32(8, 2, 1, Elem::S32, 0, 6), s32b(8, 2, 1, Elem::S32, 0, 7), rgba(8, 2, 4, Elem::U8, 0, 8),
        rgba2(8, 2, 4, Elem::U8, 0, 9);
    REQUIRE_NOTHROW(dai::imgproc::convertScale(f.view(), u16.view(), 16.0));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(f.view(), narrow.view()), ContainsSubstring("convertScale: the image sizes do not fit"));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(f.view(), s16.view()), ContainsSubstring("convertScale: wrong element type"));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(f64.view(), f.view(), 2.0), ContainsSubstring("wrong element type"));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(s32.view(), s32b.view(), 2.0), ContainsSubstring("wrong element type"));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(rgba.view(), rgba2.view(), 1.0, 0.0, ChannelSwap::Reverse), ContainsSubstring("wrong element type"));
    REQUIRE_THROWS_WITH(dai::imgproc::convertScale(f.view(), f.view(), 2.0), ContainsSubstring("overlaps"));
}
