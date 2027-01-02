#include "imgproc/Depth.hpp"

#include <catch2/catch_all.hpp>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using golden::Plane;
using golden::Result;
using golden::Rng;

void fillDepth(Plane& p, std::uint64_t seed, int maxValue) {
    Rng g(seed);
    for(int y = 0; y < p.height; ++y) {
        int level = g.below(maxValue + 1);
        const int slope = g.below(7) - 3;
        for(int x = 0; x < p.width; ++x) {
            int v = 0;
            const int k = g.below(20);
            if(k == 3) {
                v = 1 + g.below(2);
            } else if(k == 4) {
                level = g.below(maxValue + 1);
                v = level;
            } else if(k > 4) {
                level = std::min(maxValue, std::max(0, level + slope));
                v = std::min(maxValue, std::max(0, level + g.below(9) - 4));
            }
            const auto u = static_cast<std::uint16_t>(v);
            std::memcpy(p.row(y) + 2 * x, &u, 2);
        }
    }
}

Plane depthPlane(int w, int h, int pad, std::uint64_t guard, std::uint64_t seed, int maxValue) {
    Plane p(w, h, 1, Elem::U16, pad, guard);
    fillDepth(p, seed, maxValue);
    return p;
}

golden::Case spatial(std::string name, int w, int h, int pad, float alpha, int delta, int iterations, int radius, int maxValue, std::uint64_t seed) {
    return {"depth/spatial/" + name, [=] {
                Plane img = depthPlane(w, h, pad, seed * 5 + 1, seed, maxValue);
                const auto outside = img.outside();
                dai::imgproc::spatialFilter(img.view(), alpha, static_cast<std::uint8_t>(delta), iterations, static_cast<std::uint8_t>(radius));
                Result r;
                r.add(img, outside);
                return r;
            }};
}

Plane temporalFrame(int w, int h, int pad, Elem elem, int maxValue, std::uint64_t seed, int k) {
    Plane p(w, h, 1, elem, pad, seed * 7 + 2);
    if(elem == Elem::F32) {
        Rng g(seed * 131 + static_cast<std::uint64_t>(k));
        for(int y = 0; y < h; ++y)
            for(int x = 0; x < w; ++x) {
                const int r = g.below(40);
                float v = r < 6 ? 0.0f : r == 6 ? -0.0f : r == 7 ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(g.below(maxValue * 4)) / 4.0f;
                if(r == 8) v = static_cast<float>(g.below(1000)) / 7.0f;
                std::memcpy(p.row(y) + 4 * x, &v, 4);
            }
        return p;
    }
    fillDepth(p, seed * 1000 + static_cast<std::uint64_t>(k % 3), maxValue);
    Rng g(seed * 77 + static_cast<std::uint64_t>(k));
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x)
            if(g.below(8) == 0) std::memset(p.row(y) + 2 * x, 0, 2);
    return p;
}

golden::Case temporal(
    std::string name, int w, int h, int pad, Elem elem, float alpha, int delta, int mode, int frames, int first, int maxValue, std::uint64_t seed) {
    return {"depth/temporal/" + name, [=] {
                Plane acc(w, h, 1, elem, pad + 4, seed * 7 + 3), hist(w, h, 1, Elem::U8, pad + 2, seed * 7 + 4);
                for(int y = 0; y < h; ++y) {
                    std::memset(acc.row(y), 0, acc.rowBytes());
                    std::memset(hist.row(y), 0, hist.rowBytes());
                }
                const auto accOutside = acc.outside(), histOutside = hist.outside();
                Result r;
                for(int k = 0; k < frames; ++k) {
                    Plane f = temporalFrame(w, h, pad, elem, maxValue, seed, k);
                    const auto outside = f.outside();
                    dai::imgproc::temporalFilter(
                        f.view(), acc.view(), hist.view(), alpha, static_cast<std::uint8_t>(delta), static_cast<std::uint8_t>(mode), (first + k) % 8);
                    r.add(f, outside);
                }
                r.add(acc, accOutside);
                r.add(hist, histOutside);
                return r;
            }};
}

golden::Case decimation(std::string name, int w, int h, int dw, int dh, int factor, int mode, int pad, std::uint64_t seed) {
    return {"depth/decimate/" + name, [=] {
                const Plane in = depthPlane(w, h, pad, seed * 3 + 1, seed, 6080);
                Plane out(dw, dh, 1, Elem::U16, pad + 6, seed * 3 + 2);
                const auto outside = out.outside();
                dai::imgproc::decimate(in.view(), out.view(), factor, static_cast<dai::imgproc::DecimationMode>(mode));
                Result r;
                r.add(out, outside);
                return r;
            }};
}

golden::Case inPlace(std::string name, int w, int h, int pad, std::uint64_t seed, int maxValue, std::function<void(const dai::imgproc::ImageView&)> f) {
    return {"depth/" + name, [=] {
                Plane img = depthPlane(w, h, pad, seed * 3 + 1, seed, maxValue);
                const auto outside = img.outside();
                f(img.view());
                Result r;
                r.add(img, outside);
                return r;
            }};
}

golden::Case brightness(std::string name, int w, int h, int pad, int min, int max, std::uint64_t seed) {
    return {"depth/brightness/" + name, [=] {
                Plane img = depthPlane(w, h, pad, seed * 3 + 1, seed, 6080);
                Plane ref(w, h, 1, Elem::U8, pad + 3, seed * 3 + 2);
                golden::fillNoise(ref, seed + 9);
                const auto outside = img.outside();
                dai::imgproc::brightnessMask(ref.view(), img.view(), min, max);
                Result r;
                r.add(img, outside);
                return r;
            }};
}

golden::Case leftRight(std::string name, int w, int h, int pad, int maxValue, std::uint32_t threshold, bool rightToLeft, std::uint64_t seed) {
    return {"depth/left_right/" + name, [=] {
                Plane img = depthPlane(w, h, pad, seed * 3 + 1, seed, maxValue);
                const Plane other = depthPlane(w, h, pad + 2, seed * 3 + 2, seed + 101, maxValue);
                const auto outside = img.outside();
                dai::imgproc::leftRightCheck(img.view(), other.view(), threshold, rightToLeft);
                Result r;
                r.add(img, outside);
                return r;
            }};
}

golden::Case combine(std::string name, int w, int h, int numDisparities, std::uint64_t seed) {
    return {"depth/combine/" + name, [=] {
                Plane img = depthPlane(w, h, 0, seed * 3 + 1, seed, 6080);
                const Plane low = depthPlane(w / 2, (h + 1) / 2, 0, (seed + 77) * 3 + 1, seed + 77, 3040);
                const auto outside = img.outside();
                dai::imgproc::combineLevels(img.view(), low.view(), numDisparities);
                Result r;
                r.add(img, outside);
                return r;
            }};
}

golden::Case disparityU16(std::string name, int w, int h, float numerator, int scale, std::uint64_t seed) {
    return {"depth/disparity_u16/" + name, [=] {
                const Plane disp = depthPlane(w, h, 0, seed * 3 + 1, seed, 65535);
                Plane depth(w, h, 1, Elem::U16, 2, seed * 3 + 5);
                const auto outside = depth.outside();
                std::vector<std::uint16_t> table(dai::imgproc::depthTableSize);
                dai::imgproc::disparityTable(numerator, scale, table.data());
                dai::imgproc::disparityToDepth(disp.view(), depth.view(), table.data());
                Result r;
                r.add(depth, outside);
                return r;
            }};
}

golden::Case disparityF32(std::string name, int w, int h, float multiplier, std::uint64_t seed) {
    return {"depth/disparity_f32/" + name, [=] {
                Plane disp(w, h, 1, Elem::F32, 0, seed * 3 + 1);
                Rng g(seed);
                for(int y = 0; y < h; ++y)
                    for(int x = 0; x < w; ++x) {
                        const int k = g.below(30);
                        const float v = k == 0   ? 0.0f
                                        : k == 1 ? -0.0f
                                        : k == 2 ? std::numeric_limits<float>::quiet_NaN()
                                        : k == 3 ? -1.5f
                                        : k == 4 ? 1e-6f
                                                 : 0.25f + static_cast<float>(g.below(4000)) / 16.0f;
                        std::memcpy(disp.row(y) + 4 * x, &v, 4);
                    }
                Plane depth(w, h, 1, Elem::U16, 2, seed * 3 + 5);
                const auto outside = depth.outside();
                dai::imgproc::disparityToDepth(disp.view(), depth.view(), multiplier);
                Result r;
                r.add(depth, outside);
                return r;
            }};
}

golden::Case transpose(std::string name, int w, int h, int pad, int kind, std::uint64_t seed) {
    return {"depth/transpose/" + name, [=] {
                const Elem e = kind == 1 ? Elem::F32 : Elem::U16;
                Plane src(w, h, 1, e, pad * static_cast<int>(dai::imgproc::elemSize(e)), seed * 3 + 1);
                Rng g(seed);
                for(int y = 0; y < h; ++y)
                    for(int x = 0; x < w; ++x) {
                        if(kind == 1) {
                            const int k = g.below(20);
                            auto bits = static_cast<std::uint32_t>(g.next());
                            float v;
                            std::memcpy(&v, &bits, 4);
                            if(k > 2) {
                                v = static_cast<float>(g.below(2000000)) - 1000000.0f;
                                v /= static_cast<float>(1 + g.below(5000));
                            }
                            std::memcpy(src.row(y) + 4 * x, &v, 4);
                        } else {
                            const auto v = static_cast<std::uint16_t>(g.next());
                            std::memcpy(src.row(y) + 2 * x, &v, 2);
                        }
                    }
                Plane out(h, w, 1, Elem::U8, pad + 1, seed * 3 + 3);
                const auto outside = out.outside();
                std::vector<std::uint8_t> table(dai::imgproc::depthTableSize);
                Rng t(seed);
                for(auto& v : table) v = static_cast<std::uint8_t>(t.next());
                dai::imgproc::transposeHalfTable(src.view(), out.view(), table.data());
                Result r;
                r.add(out, outside);
                return r;
            }};
}

std::vector<golden::Case> cases() {
    const float nan = std::numeric_limits<float>::quiet_NaN(), inf = std::numeric_limits<float>::infinity();
    using dai::imgproc::ImageView;
    return {
        spatial("1x1", 1, 1, 0, 0.5f, 128, 1, 0, 6080, 1),
        spatial("2x3-pad", 2, 3, 6, 0.37f, 160, 2, 3, 65535, 2),
        spatial("17x5-alpha1", 17, 5, 0, 1.0f, 128, 3, 1, 6080, 3),
        spatial("64x33-alpha0", 64, 33, 6, 0.0f, 160, 1, 4, 6080, 4),
        spatial("640x400", 640, 400, 0, 0.5f, 128, 2, 2, 6080, 5),
        spatial("radius255", 64, 33, 0, 0.5f, 40, 1, 255, 6080, 6),
        spatial("alpha-nan", 17, 5, 0, nan, 255, 1, 1, 6080, 7),
        spatial("alpha1.5", 64, 33, 0, 1.5f, 255, 2, 2, 6080, 8),
        spatial("alpha-inf", 17, 5, 0, -inf, 255, 1, 0, 6080, 9),
        spatial("iterations-1", 17, 5, 0, 0.5f, 255, -1, 1, 6080, 10),
        temporal("u16-1x1", 1, 1, 0, Elem::U16, 0.4f, 128, 3, 10, 0, 6080, 11),
        temporal("f32-7x3", 7, 3, 12, Elem::F32, 0.0f, 128, 1, 10, 5, 190, 12),
        temporal("u16-64x33-mode8", 64, 33, 0, Elem::U16, 1.0f, 200, 8, 10, 3, 6080, 13),
        temporal("f32-64x33-mode4", 64, 33, 12, Elem::F32, 0.73f, 200, 4, 10, 7, 190, 14),
        temporal("u16-640x400-mode2", 640, 400, 0, Elem::U16, 0.4f, 128, 2, 3, 0, 6080, 15),
        temporal("f32-640x400-mode6", 640, 400, 0, Elem::F32, 0.5f, 60, 6, 3, 6, 190, 16),
        temporal("u16-mode0", 33, 9, 0, Elem::U16, 0.5f, 100, 0, 10, 2, 6080, 17),
        temporal("u16-mode9", 33, 9, 0, Elem::U16, 0.5f, 100, 9, 10, 2, 6080, 18),
        temporal("u16-alpha1.5", 33, 9, 0, Elem::U16, 1.5f, 255, 3, 6, 0, 6080, 19),
        temporal("f32-alpha-nan", 33, 9, 0, Elem::F32, nan, 255, 3, 6, 0, 6080, 20),
        decimation("1x1-f2-skip", 1, 1, 1, 1, 2, 0, 0, 21),
        decimation("17x9-f2-median", 17, 9, 16, 4, 2, 1, 8, 22),
        decimation("17x9-f3-median", 17, 9, 5, 3, 3, 1, 0, 23),
        decimation("64x33-f3-mean", 64, 33, 32, 12, 3, 2, 8, 24),
        decimation("64x33-f4-mean", 64, 33, 16, 8, 4, 2, 0, 25),
        decimation("64x33-f4-median", 64, 33, 16, 8, 4, 1, 0, 26),
        decimation("64x33-f3-skip", 64, 33, 21, 11, 3, 0, 0, 27),
        decimation("64x33-f4-skip", 64, 33, 16, 8, 4, 0, 0, 28),
        decimation("1280x800-f2-median", 1280, 800, 640, 400, 2, 1, 0, 30),
        decimation("1280x800-f2-mean", 1280, 800, 640, 400, 2, 2, 0, 31),
        decimation("1280x800-f3-median", 1280, 800, 432, 266, 3, 1, 0, 32),
        decimation("100x50-f9-mean", 100, 50, 11, 5, 9, 2, 0, 33),
        decimation("364x182-f182-mean", 364, 182, 2, 1, 182, 2, 0, 34),
        decimation("64x33-f2-mode-1", 64, 33, 32, 16, 2, -1, 0, 35),
        inPlace("range/18x7", 18, 7, 4, 36, 6080, [](const ImageView& v) { dai::imgproc::rangeMask(v, 100, 3000); }),
        inPlace("range/max-below-min", 18, 7, 0, 37, 6080, [](const ImageView& v) { dai::imgproc::rangeMask(v, 5000, 4000); }),
        inPlace("range/640x400", 640, 400, 0, 38, 65535, [](const ImageView& v) { dai::imgproc::rangeMask(v, 0, 4000); }),
        brightness("18x7", 18, 7, 4, 20, 200, 39),
        brightness("640x400", 640, 400, 0, -5, 250, 40),
        inPlace("scale/8", 18, 7, 4, 41, 6080, [](const ImageView& v) { dai::imgproc::scaleDisparity(v, 8); }),
        inPlace("scale/3", 18, 7, 0, 42, 65535, [](const ImageView& v) { dai::imgproc::scaleDisparity(v, 3); }),
        inPlace("scale/0", 18, 7, 0, 43, 6080, [](const ImageView& v) { dai::imgproc::scaleDisparity(v, 0); }),
        inPlace("scale/32768", 640, 400, 0, 44, 6080, [](const ImageView& v) { dai::imgproc::scaleDisparity(v, 32768); }),
        leftRight("1x1", 1, 1, 0, 1520, 10, false, 70),
        leftRight("2x3-pad-r2l", 2, 3, 6, 1520, 10, true, 71),
        leftRight("17x5-full-range", 17, 5, 0, 65535, 10, false, 72),
        leftRight("33x9-full-range-r2l", 33, 9, 4, 65535, 100, true, 73),
        leftRight("640x400", 640, 400, 0, 1520, 40, false, 74),
        leftRight("640x400-r2l", 640, 400, 0, 1520, 40, true, 75),
        leftRight("4500x3", 4500, 3, 0, 65535, 10, false, 76),
        leftRight("threshold0", 64, 33, 0, 1520, 0, false, 77),
        leftRight("threshold2048", 64, 33, 0, 65535, 2048, true, 78),
        leftRight("threshold2049", 64, 33, 0, 65535, 2049, false, 79),
        leftRight("threshold-ffff_ffff", 64, 33, 0, 65535, 0xFFFFFFFFu, true, 80),
        combine("18x7", 18, 7, 64, 45),
        combine("17x7", 17, 7, 64, 46),
        combine("3x7", 3, 7, 1, 47),
        combine("641x400", 641, 400, 96, 48),
        disparityU16("18x7", 18, 7, 60000.0f, 8, 49),
        disparityU16("negative", 18, 7, -10.0f, 1, 50),
        disparityU16("huge", 18, 7, 3.0e38f, 16, 51),
        disparityU16("640x400", 640, 400, 6000.0f, 3, 52),
        disparityF32("18x7", 18, 7, 600.0f, 53),
        disparityF32("negative", 18, 7, -3.0f, 54),
        disparityF32("huge", 18, 7, 1e9f, 55),
        disparityF32("640x400", 640, 400, 60000.0f, 56),
        transpose("half-1x1", 1, 1, 0, 0, 64),
        transpose("half-33x70", 33, 70, 3, 0, 65),
        transpose("float-33x70", 33, 70, 3, 1, 66),
        transpose("half-640x480", 640, 480, 0, 0, 68),
        transpose("float-640x480", 640, 480, 0, 1, 69),
    };
}

}  // namespace

TEST_CASE("depth: the kernels equal the recorded hashes of the b00c39770 firmware loops at each SIMD level", "[imgproc][depth]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/depth.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("depth: an invalid argument throws std::runtime_error with the function name", "[imgproc][depth]") {
    Plane img(8, 4, 1, Elem::U16, 0, 1);
    REQUIRE_THROWS_WITH(dai::imgproc::decimate(img.view(), img.view(), 0, dai::imgproc::DecimationMode::NonZeroMean),
                        Catch::Matchers::ContainsSubstring("decimate"));
}

TEST_CASE("depth: the depth of a smaller disparity is never smaller and stops at 65535", "[imgproc][depth]") {
    std::vector<std::uint16_t> table(dai::imgproc::depthTableSize);
    for(const float numerator : {60000.0f, 6000.0f, 75.0f}) {
        INFO("numerator " << numerator);
        dai::imgproc::disparityTable(numerator, 8, table.data());
        CHECK(table[0] == 0);
        for(std::size_t d = 1; d + 1 < table.size(); ++d) {
            INFO("disparity " << d);
            REQUIRE(table[d] >= table[d + 1]);
        }
        CHECK(table[1] == std::min(65535.0f, numerator * 16 * 8));
    }
}
