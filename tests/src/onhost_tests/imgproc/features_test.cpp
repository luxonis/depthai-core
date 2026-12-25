#include "imgproc/Features.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <exception>
#include <limits>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using golden::Plane;
using golden::Result;
using golden::Rng;

template <typename T>
void put(Result& r, const T& v) {
    r.add(&v, sizeof v);
}

Result error() {
    Result r;
    r.add("error", 5);
    return r;
}

Plane scene(int w, int h, int ch, int pad, std::uint64_t seed) {
    Plane p(w, h, ch, Elem::U8, pad, seed * 7 + 1);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x)
            for(int c = 0; c < ch; ++c) p.row(y)[x * ch + c] = static_cast<std::uint8_t>(40 + 20 * c + (x * 37 / (w + 1) + y * 29 / (h + 1)) % 96);
    Rng g(seed);
    const int shapes = 8 + w * h / 900, side = std::max(8, std::min(w, h) / 12);
    for(int k = 0; k < shapes; ++k) {
        const int x0 = g.below(w), y0 = g.below(h);
        const int rw = 4 + g.below(side), rh = 4 + g.below(side);
        std::array<int, 4> color{};
        for(auto& v : color) v = g.below(256);
        for(int y = y0; y < std::min(h, y0 + rh); ++y)
            for(int x = x0; x < std::min(w, x0 + rw); ++x)
                for(int c = 0; c < ch; ++c) p.row(y)[x * ch + c] = static_cast<std::uint8_t>(color[c]);
    }
    for(int y = 0; y < h; ++y)
        for(std::size_t i = 0; i < p.rowBytes(); ++i) p.row(y)[i] = static_cast<std::uint8_t>(std::clamp(p.row(y)[i] + g.below(5) - 2, 0, 255));
    return p;
}

golden::Case orb(std::string name, int w, int h, int ch, int pad, int maxFeatures, std::uint64_t seed) {
    return {"features/orb/" + name, [=] {
                const Plane in = scene(w, h, ch, pad, seed);
                try {
                    const auto f = dai::imgproc::orbFeatures(in.view(), maxFeatures);
                    Result r;
                    put(r, f.imageSize.width);
                    put(r, f.imageSize.height);
                    for(const auto& k : f.keypoints) {
                        put(r, k.x);
                        put(r, k.y);
                        put(r, k.angle);
                        put(r, k.response);
                        put(r, k.octave);
                    }
                    r.add(f.descriptors.data(), f.descriptors.size());
                    return r;
                } catch(const std::exception&) {
                    return error();
                }
            }};
}

enum class Descriptors : int { Clustered = 0, Random = 1, Identical = 2, FewBits = 3 };

dai::imgproc::ImageFeatures descriptors(Descriptors kind, int n, int bases, int flips, std::uint64_t seed, std::uint64_t baseSeed) {
    Rng g(seed), b(baseSeed);
    std::vector<std::array<std::uint8_t, 32>> base(static_cast<std::size_t>(std::max(1, bases)));
    for(auto& d : base)
        for(auto& x : d) x = static_cast<std::uint8_t>(b.next() >> 56);
    dai::imgproc::ImageFeatures f;
    f.imageSize = {640, 480};
    for(int i = 0; i < n; ++i) {
        dai::imgproc::KeyPoint k;
        k.x = static_cast<float>(g.below(640));
        k.y = static_cast<float>(g.below(480));
        f.keypoints.push_back(k);
        std::array<std::uint8_t, 32> d{};
        if(kind == Descriptors::Random)
            for(auto& x : d) x = static_cast<std::uint8_t>(g.next() >> 56);
        if(kind == Descriptors::Identical) d = base[0];
        if(kind == Descriptors::Clustered || kind == Descriptors::FewBits) {
            d = base[static_cast<std::size_t>(g.below(static_cast<int>(base.size())))];
            const int count = flips > 0 ? g.below(flips + 1) : 0;
            for(int j = 0; j < count; ++j) {
                const int bit = kind == Descriptors::FewBits ? g.below(24) : g.below(256);
                d[static_cast<std::size_t>(bit / 8)] ^= static_cast<std::uint8_t>(1 << (bit % 8));
            }
        }
        f.descriptors.insert(f.descriptors.end(), d.begin(), d.end());
    }
    return f;
}

golden::Case match(std::string name, int n1, int n2, Descriptors kind, float conf, std::uint64_t rngState, std::uint64_t seed) {
    return {"features/match/" + name, [=] {
                const auto f1 = descriptors(kind, n1, 20, 6, seed * 5 + 1, seed), f2 = descriptors(kind, n2, 20, 6, seed * 5 + 2, seed);
                try {
                    Result r;
                    std::uint64_t state = rngState;
                    for(const auto& m : dai::imgproc::matchFeatures(f1, f2, conf, state)) {
                        put(r, m.query);
                        put(r, m.train);
                    }
                    put(r, state);
                    return r;
                } catch(const std::exception&) {
                    return error();
                }
            }};
}

enum class Values : int { Normal = 0, Ties = 1, Nan = 2, Inf = 3, Zeros = 4 };

std::vector<double> dotDescriptors(int n, int size, Values kind, Rng& g) {
    std::vector<double> d(static_cast<std::size_t>(n) * size);
    for(auto& v : d) {
        const int p = g.below(1000);
        v = (static_cast<double>(g.below(2001)) - 1000.0) / 8000.0 + static_cast<double>(g.below(1 << 20)) * 1e-12;
        if(kind == Values::Ties) v = (g.below(5) - 2) / 8.0;
        if(kind == Values::Nan && p < 3) v = std::numeric_limits<double>::quiet_NaN();
        if(kind == Values::Inf && p < 3) v = p < 1 ? -INFINITY : INFINITY;
        if(kind == Values::Zeros) v = p < 450 ? 0.0 : p < 900 ? -0.0 : p < 950 ? 1e-3 : -1e-3;
    }
    return d;
}

golden::Case dot(std::string name, int n, int m, int size, Values kind, std::uint64_t seed) {
    return {"features/dot/" + name, [=] {
                Rng g(seed);
                const auto a = dotDescriptors(n, size, kind, g), b = dotDescriptors(m, size, kind, g);
                try {
                    const auto d = dai::imgproc::matchByDotProduct(a.data(), n, b.data(), m, size);
                    Result r;
                    r.add(d.bestTarget.data(), d.bestTarget.size() * sizeof(std::uint32_t));
                    r.add(d.bestValue.data(), d.bestValue.size() * sizeof(double), Elem::F64);
                    r.add(d.bestReference.data(), d.bestReference.size() * sizeof(std::uint32_t));
                    return r;
                } catch(const std::exception&) {
                    return error();
                }
            }};
}

}  // namespace

TEST_CASE("features: the LSH matcher equals the recorded OpenCV 4.11 hashes", "[imgproc][features]") {
    constexpr std::uint64_t fixed = 0xffffffffffffffffull;
    const std::vector<golden::Case> cases{
        match("0x0", 0, 0, Descriptors::Clustered, 0.3f, fixed, 1),
        match("0x5", 0, 5, Descriptors::Clustered, 0.3f, fixed, 2),
        match("1x5", 1, 5, Descriptors::Random, 0.3f, fixed, 3),
        match("2x2-random", 2, 2, Descriptors::Random, 0.3f, 12345, 4),
        match("3x40-identical", 3, 40, Descriptors::Identical, 0.3f, fixed, 5),
        match("50x60-fewbits", 50, 60, Descriptors::FewBits, 0.3f, 0x9E3779B97F4A7C15ull, 6),
        match("300x280-clustered", 300, 280, Descriptors::Clustered, 0.3f, fixed, 7),
        match("1500x1500-clustered", 1500, 1500, Descriptors::Clustered, 0.3f, 77, 8),
        match("200x220-conf0", 200, 220, Descriptors::Clustered, 0.0f, fixed, 9),
        match("200x220-conf1", 200, 220, Descriptors::Clustered, 1.0f, fixed, 10),
    };
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/features.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("features: the dot product matcher equals the recorded hashes of the XFeat matrix code", "[imgproc][features]") {
    const std::vector<golden::Case> cases{
        dot("0x5", 0, 5, 4, Values::Normal, 1),
        dot("1x1x1", 1, 1, 1, Values::Normal, 2),
        dot("1x7x3", 1, 7, 3, Values::Normal, 3),
        dot("7x1x3", 7, 1, 3, Values::Normal, 4),
        dot("3x5x0", 3, 5, 0, Values::Normal, 5),
        dot("17x33x65", 17, 33, 65, Values::Normal, 6),
        dot("129x130x64", 129, 130, 64, Values::Normal, 7),
        dot("300x400x128", 300, 400, 128, Values::Normal, 8),
        dot("1000x1000x64", 1000, 1000, 64, Values::Normal, 9),
        dot("200x260x64-ties", 200, 260, 64, Values::Ties, 10),
        dot("150x140x16-nan", 150, 140, 16, Values::Nan, 11),
        dot("150x140x16-inf", 150, 140, 16, Values::Inf, 12),
        dot("90x70x5-zeros", 90, 70, 5, Values::Zeros, 13),
        dot("3x300x64-ties", 3, 300, 64, Values::Ties, 14),
    };
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/features_dot.tsv"), Catch::Matchers::IsEmpty());
}

#ifdef GOLDEN_GLIBC_MATH
TEST_CASE("features: ORB keypoints and descriptors equal the recorded OpenCV 4.11 hashes (glibc pow, sin, cos)", "[imgproc][features]") {
    const std::vector<golden::Case> cases{
        orb("1x1-c1", 1, 1, 1, 0, 1500, 11),
        orb("40x40-c3", 40, 40, 3, 0, 1500, 12),
        orb("64x70-c1", 64, 70, 1, 0, 1500, 13),
        orb("200x150-c3-pad", 200, 150, 3, 7, 1500, 14),
        orb("320x240-c4", 320, 240, 4, 0, 1500, 15),
        orb("640x480-c3", 640, 480, 3, 0, 1500, 16),
        orb("640x480-c1-n10", 640, 480, 1, 0, 10, 17),
        orb("1000x600-c3-n5000", 1000, 600, 3, 0, 5000, 18),
    };
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/features_libm.tsv"), Catch::Matchers::IsEmpty());
}
#endif
