#include "imgproc/Gpu.hpp"

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstring>
#include <memory>

#include "golden.hpp"
#include "imgproc/Depth.hpp"

namespace {
using dai::imgproc::Elem;
using golden::Plane;
using golden::Rng;
namespace ip = dai::imgproc;
namespace gp = dai::imgproc::gpu;

enum class Kind { Warp, Remap };

struct PlaneSpec {
    Kind kind;
    int cn, sw, sh, dw, dh;
    Elem elem = Elem::U8;
};

std::string nameOf(const PlaneSpec& s) {
    const char* kinds[] = {"warp", "remap"};
    return std::string(kinds[static_cast<int>(s.kind)]) + (s.elem == Elem::U16 ? "-u16" : "") + "c" + std::to_string(s.cn) + "-" + std::to_string(s.sw) + "x"
           + std::to_string(s.sh) + "-" + std::to_string(s.dw) + "x" + std::to_string(s.dh);
}

void fill(Plane& p, std::uint64_t seed) {
    if(seed % 2 == 1)
        golden::fillNoise(p, seed);
    else
        golden::fillSmooth(p, seed);
}

double sixtyFourths(Rng& g, int lo, int hi) {
    return (lo + g.below(hi - lo + 1)) / 64.0;
}

ip::Affine forwardAffine(const PlaneSpec& s, Rng& g) {
    const double sx = static_cast<double>(s.dw) / s.sw * sixtyFourths(g, 56, 72), sy = static_cast<double>(s.dh) / s.sh * sixtyFourths(g, 56, 72);
    return {sx, sixtyFourths(g, -12, 12) * sx, sixtyFourths(g, -64, 64), sixtyFourths(g, -12, 12) * sy, sy, sixtyFourths(g, -64, 64)};
}

struct Resources {
    std::unique_ptr<gp::AffineTables> warp;
    ip::FixedMap map;
    std::unique_ptr<gp::MapCopy> remap;
};

golden::Result runPlanes(const std::vector<PlaneSpec>& specs, int pad, std::uint64_t seed) {
    Rng g(seed);
    std::vector<std::unique_ptr<Plane>> src, dst;
    std::vector<Resources> res(specs.size());
    std::vector<gp::PlaneJob> jobs(specs.size());
    std::vector<std::vector<std::uint8_t>> before;
    for(std::size_t i = 0; i < specs.size(); ++i) {
        const auto& s = specs[i];
        src.push_back(std::make_unique<Plane>(s.sw, s.sh, s.cn, s.elem, pad, seed * 5 + i));
        fill(*src[i], seed + i);
        dst.push_back(std::make_unique<Plane>(s.dw, s.dh, s.cn, s.elem, pad, seed * 11 + i));
        before.push_back(dst[i]->outside());
        auto& job = jobs[i];
        job.src = static_cast<const Plane&>(*src[i]).view();
        job.dst = dst[i]->view();
        job.value = {static_cast<double>(g.below(256)), static_cast<double>(g.below(256)), static_cast<double>(g.below(256)), 0};
        const ip::Size to{s.dw, s.dh};
        if(s.kind == Kind::Warp) {
            res[i].warp = std::make_unique<gp::AffineTables>(forwardAffine(s, g), to);
            job.warp = res[i].warp.get();
        } else {
            const auto m = forwardAffine(s, g);
            const ip::Mat3 h({m[0], m[1], m[2], m[3], m[4], m[5], (g.below(61) - 30) * 1e-5, (g.below(61) - 30) * 1e-5, 1.0});
            res[i].map = ip::warpPerspectiveMap(to, h);
            res[i].remap = std::make_unique<gp::MapCopy>(res[i].map.view());
            job.remap = res[i].remap.get();
        }
    }
    gp::planes(jobs.data(), jobs.size());
    golden::Result r;
    for(std::size_t i = 0; i < specs.size(); ++i) r.add(*dst[i], before[i]);
    return r;
}

golden::Result runMedian(Elem elem, int w, int h, int ksize, int pad, std::uint64_t seed) {
    Plane s(w, h, 1, elem, pad, seed * 3), d(w, h, 1, elem, pad, seed * 5);
    golden::fillNoise(s, seed);
    const auto before = d.outside();
    gp::medianBlur(static_cast<const Plane&>(s).view(), d.view(), ksize);
    golden::Result r;
    r.add(d, before);
    return r;
}

void fillDisparity(Plane& d, std::uint64_t seed) {
    Rng g(seed);
    for(int y = 0; y < d.height; ++y) {
        auto* row = reinterpret_cast<std::uint16_t*>(d.row(y));
        for(int x = 0; x < d.width; ++x) {
            const int region = ((x / 9) * 7 + (y / 5) * 13 + static_cast<int>(seed % 7)) % 11;
            const int noise = g.below(100);
            const int jitter = noise < 9 ? g.below(1000) : g.below(3);
            row[x] = static_cast<std::uint16_t>(region == 0 || noise < 6 ? 0 : region * 90 + (x + y) % 9 + jitter);
        }
    }
}

gp::DepthChainParams randomChain(Rng& g, int w, int h) {
    gp::DepthChainParams p;
    if(g.below(3) == 0) {
        p.brightMin = g.below(60);
        p.brightMax = 150 + g.below(106);
    }
    const int scales[] = {1, 2, 4, 8, 13};
    p.scale = scales[g.below(5)];
    std::array<std::int32_t, 5> order = {1, 2, 3, 4, 5};
    for(int i = 4; i > 0; --i) std::swap(order[static_cast<std::size_t>(i)], order[static_cast<std::size_t>(g.below(i + 1))]);
    for(auto& o : order)
        if(g.below(6) == 0) o = 0;
    p.order = order;
    const int medians[] = {0, 3, 5};
    p.median = medians[g.below(3)];
    p.decFactor = 1 + g.below(4);
    if(w / p.decFactor == 0 || h / p.decFactor == 0) p.decFactor = 1;
    p.decMode = g.below(4);
    p.decWidth = (w / p.decFactor + 15) / 16 * 16;
    p.decHeight = (h / p.decFactor + 1) / 2 * 2;
    p.speckleOn = g.below(2);
    p.speckleRange = g.below(300);
    p.speckleDiff = g.below(600);
    const float alphas[] = {0.f, 0.3f, 0.5f, 1.f, 0.37f, 0.8f};
    p.spatialOn = g.below(2);
    p.spatialAlpha = alphas[g.below(6)];
    p.spatialDelta = g.below(256);
    p.spatialIterations = g.below(4);
    p.spatialRadius = g.below(5);
    p.temporalOn = g.below(2);
    p.temporalAlpha = alphas[g.below(6)];
    p.temporalDelta = g.below(256);
    p.temporalMode = g.below(10);
    p.rangeMin = g.below(3000);
    p.rangeMax = 2000 + g.below(63000);
    return p;
}

golden::Result runDepth(int w, int h, int frames, std::uint64_t seed) {
    Rng g(seed);
    auto c = randomChain(g, w, h);
    const bool dec = c.decFactor > 1 && std::find(c.order.begin(), c.order.end(), 1) != c.order.end();
    const int ow = dec ? c.decWidth : w, oh = dec ? c.decHeight : h;
    int tw = w, th = h;
    for(const auto f : c.order) {
        if(f == 5) break;
        if(f == 1 && c.decFactor > 1) tw = c.decWidth, th = c.decHeight;
    }
    Plane in(w, h, 1, Elem::U16, 0, seed * 3), ref(w, h, 1, Elem::U8, 0, seed * 5), out(ow, oh, 1, Elem::U16, 0, seed * 7),
        depth(ow, oh, 1, Elem::U16, 0, seed * 11);
    std::array<Plane, 2> acc = {Plane(tw, th, 1, Elem::U16, 0, 13), Plane(tw, th, 1, Elem::U16, 0, 17)};
    std::array<Plane, 2> hist = {Plane(tw, th, 1, Elem::U8, 0, 19), Plane(tw, th, 1, Elem::U8, 0, 23)};
    for(auto* s : {&acc[0], &acc[1], &hist[0], &hist[1]})
        for(int y = 0; y < s->height; ++y) std::memset(s->row(y), 0, s->rowBytes());
    std::vector<std::uint16_t> values(ip::depthTableSize);
    for(std::uint32_t v = 1; v < values.size(); ++v)
        values[v] = static_cast<std::uint16_t>(std::min(65535u, 105900000u * static_cast<std::uint32_t>(c.scale) / v));
    const gp::DepthTable table(values.data());
    golden::Result r;
    int cur = 0;
    for(int f = 0; f < frames; ++f) {
        fillDisparity(in, seed * 31 + static_cast<std::uint64_t>(f));
        fill(ref, seed * 37 + static_cast<std::uint64_t>(f));
        c.temporalIndex = f % 8;
        const gp::In reference(static_cast<const Plane&>(ref).view());
        const gp::Out o(out.view()), d(depth.view());
        const gp::DepthState sIn{static_cast<const Plane&>(acc[cur]).view(), static_cast<const Plane&>(hist[cur]).view()};
        const gp::DepthStateOut sOut{acc[1 - cur].view(), hist[1 - cur].view()};
        const auto beforeOut = out.outside(), beforeDepth = depth.outside();
        gp::depthChain(c, static_cast<const Plane&>(in).view(), c.brightMax < 255 || c.brightMin > 0 ? &reference : nullptr, &o, &d, sIn, sOut, &table);
        cur = 1 - cur;
        r.add(out, beforeOut);
        r.add(depth, beforeDepth);
    }
    r.add(acc[cur], acc[cur].outside());
    r.add(hist[cur], hist[cur].outside());
    return r;
}

golden::Result runVpp(int w, int h, int ksize, bool withConfidence, int iterations, std::uint64_t seed) {
    Rng g(seed);
    Plane s(w, h, 1, Elem::U8, 0, seed * 3), c(w, h, 1, Elem::F32, 0, seed * 5), m(w, h, 1, Elem::U8, 0, seed * 7);
    fill(s, seed);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x) {
            const float v = static_cast<float>(g.below(1000)) / 999.f;
            std::memcpy(c.row(y) + 4 * x, &v, 4);
        }
    const double texture = g.below(4) == 0 ? 0.5 : static_cast<double>(g.below(3000));
    const double confidence = static_cast<double>(g.below(100)) / 99.0;
    const gp::In conf(static_cast<const Plane&>(c).view());
    const auto before = m.outside();
    gp::vppMask(static_cast<const Plane&>(s).view(), withConfidence ? &conf : nullptr, m.view(), ksize, texture, confidence, iterations);
    golden::Result r;
    r.add(m, before);
    return r;
}

std::vector<golden::Case> cases() {
    std::vector<golden::Case> out;
    std::uint64_t seed = 1;
    const auto planes = [&](const std::vector<PlaneSpec>& specs, int pad) {
        std::string name = "gpu.planes";
        for(const auto& s : specs) name += "/" + nameOf(s);
        name += "/pad" + std::to_string(pad) + "/s" + std::to_string(seed);
        out.push_back({name, [specs, pad, s = seed] { return runPlanes(specs, pad, s); }});
        ++seed;
    };
    for(const auto kind : {Kind::Warp, Kind::Remap})
        for(int cn = 1; cn <= 3; ++cn) {
            planes({{kind, cn, 1, 1, 2, 2}}, 0);
            planes({{kind, cn, 2, 2, 3, 1}}, 3);
            planes({{kind, cn, 37, 23, 29, 31}}, cn);
            planes({{kind, cn, 64, 48, 33, 17}}, 0);
        }
    for(const auto kind : {Kind::Warp, Kind::Remap}) planes({{kind, 3, 1280, 720, 640, 384}}, 0);
    for(const auto kind : {Kind::Warp, Kind::Remap}) planes({{kind, 1, 640, 480, 320, 320}, {kind, 2, 320, 240, 160, 160}}, 2);
    planes({{Kind::Warp, 1, 97, 61, 50, 40}, {Kind::Remap, 1, 97, 61, 50, 40}}, 1);
    planes({{Kind::Warp, 1, 64, 48, 33, 17, Elem::U16}}, 0);
    planes({{Kind::Warp, 1, 64, 48, 33, 17}, {Kind::Remap, 1, 64, 48, 32, 24, Elem::U16}}, 0);
    const auto median = [&](Elem elem, int w, int h, int ksize, int pad) {
        out.push_back({"gpu.median/" + std::string(elem == Elem::U16 ? "u16" : "u8") + "/" + std::to_string(w) + "x" + std::to_string(h) + "/k"
                           + std::to_string(ksize) + "/pad" + std::to_string(pad) + "/s" + std::to_string(seed),
                       [=, s = seed] { return runMedian(elem, w, h, ksize, pad, s); }});
        ++seed;
    };
    for(const int ksize : {3, 5}) {
        for(const auto& [w, h] : std::vector<std::pair<int, int>>{{1, 1}, {2, 2}, {5, 3}, {13, 9}, {37, 11}}) median(Elem::U16, w, h, ksize, 2 * (w % 3));
        median(Elem::U16, 640, 400, ksize, 0);
    }
    median(Elem::U8, 37, 11, 5, 0);
    const auto depth = [&](int w, int h, int frames) {
        out.push_back({"gpu.depth/" + std::to_string(w) + "x" + std::to_string(h) + "/f" + std::to_string(frames) + "/s" + std::to_string(seed),
                       [=, s = seed] { return runDepth(w, h, frames, s); }});
        ++seed;
    };
    for(int k = 0; k < 12; ++k) depth(37 + 11 * k, 21 + 5 * k, 1 + k % 9);
    depth(1280, 800, 4);
    const auto vpp = [&](int w, int h, int ksize, bool withConfidence, int iterations) {
        out.push_back({"gpu.vpp/" + std::to_string(w) + "x" + std::to_string(h) + "/k" + std::to_string(ksize) + (withConfidence ? "/conf" : "") + "/i"
                           + std::to_string(iterations) + "/s" + std::to_string(seed),
                       [=, s = seed] { return runVpp(w, h, ksize, withConfidence, iterations, s); }});
        ++seed;
    };
    const int ksizes[] = {-1, 1, 3, 5, 7, 9};
    const int iterations[] = {-1, 0, 1, 3};
    for(int k = 0; k < 12; ++k) vpp(63 + 7 * k, 41 + 3 * k, ksizes[k % 6], k % 2 == 0, iterations[k % 4]);
    vpp(1, 1, 3, true, 1);
    vpp(2, 3, 5, false, 2);
    vpp(1280, 800, 3, true, 2);
    return out;
}
}  // namespace

TEST_CASE("gpu: the GPU forms (on the GPU when there is one, else the CPU kernels) equal the recorded hashes", "[imgproc][gpu]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/gpu.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("gpu: warmupPlanes matches GPU availability without throwing", "[imgproc][gpu]") {
    const bool ready = gp::warmupPlanes();
    if(!gp::available()) CHECK_FALSE(ready);
}

TEST_CASE("gpu: the resize tables of a crop do not fit a crop with another start", "[imgproc][gpu]") {
    ip::ResizePlan plan, moved;
    plan.prepare({64, 48}, {32, 24}, 0.5, 0.5, 0.25, 0, Elem::U8, 1);
    moved.prepare({64, 48}, {32, 24}, 0.5, 0.5, 0.75, 0, Elem::U8, 1);
    const gp::ResizeTables tables(plan);
    CHECK(tables.fits(plan));
    CHECK_FALSE(tables.fits(moved));
}
