#include "imgproc/Tensor.hpp"

#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>
#include <limits>

#include "fp16/fp16.h"
#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using dai::imgproc::Elem;
using golden::Plane;
using golden::Result;

const char* elemName(Elem e) {
    static const char* names[] = {"u8", "s8", "u16", "s16", "f16", "s32", "f32", "f64"};
    return names[static_cast<int>(e)];
}

void fillScores(std::vector<std::uint8_t>& bytes, Elem e, std::uint64_t seed, bool ties) {
    golden::Rng g(seed);
    const std::size_t es = ip::elemSize(e);
    const std::uint16_t halves[] = {0x0000, 0x8000, 0x7c00, 0xfc00, 0x7e00, 0xfe00, 0x7c01, 0x0001, 0x8001, 0x3c00, 0xbc00, 0x7bff, 0x34cd, 0x34ce};
    const double floats[] = {0.0, -0.0, HUGE_VAL, -HUGE_VAL, std::nan(""), 1.0, -1.0, 0.3, 0.30000001, 1e-40, 255.0, 3e38};
    for(std::size_t i = 0; i + es <= bytes.size(); i += es) {
        std::uint8_t* at = bytes.data() + i;
        const int k = g.below(8);
        switch(e) {
            case Elem::F16: {
                const auto h = ties ? static_cast<std::uint16_t>(0x3800 + g.below(3)) : k == 0 ? halves[g.below(14)] : static_cast<std::uint16_t>(g.next());
                std::memcpy(at, &h, 2);
                break;
            }
            case Elem::F32: {
                const float f = ties     ? 0.25f * g.below(3)
                                : k == 0 ? static_cast<float>(floats[g.below(12)])
                                         : static_cast<float>(g.below(2001) - 1000) / 997.0f;
                std::memcpy(at, &f, 4);
                break;
            }
            case Elem::F64: {
                const double d = ties ? 0.25 * g.below(3) : k == 0 ? floats[g.below(12)] : (g.below(2001) - 1000) / 997.0;
                std::memcpy(at, &d, 8);
                break;
            }
            default:
                for(std::size_t b = 0; b < es; ++b) at[b] = ties ? (b == 0 ? static_cast<std::uint8_t>(g.below(3)) : 0) : static_cast<std::uint8_t>(g.next());
        }
    }
}

struct Layout {
    const char* name;
    bool interleaved;
    int step;
    int pad;
};

Result argmax(Elem e, const Layout& l, int w, int h, int channels, bool background, double threshold, std::uint64_t seed, bool ties) {
    const std::size_t es = ip::elemSize(e);
    const int inW = w * l.step, inH = h * l.step;
    ip::TensorStrides s{};
    std::size_t bytes = 0;
    if(l.interleaved) {
        s.column = std::max(channels, 1) * es + l.pad * es;
        s.row = inW * s.column;
        s.channel = es;
        bytes = inH * s.row;
    } else {
        s.column = es;
        s.row = inW * es + l.pad * es;
        s.channel = inH * s.row;
        bytes = std::max(channels, 1) * s.channel;
    }
    std::vector<std::uint8_t> scores(bytes);
    fillScores(scores, e, seed, ties);
    s.row *= l.step;
    s.column *= l.step;
    Plane out(w, h, 1, Elem::U8, 7, seed * 7 + 2);
    const auto before = out.outside();
    ip::tensorArgmax(scores.data(), scores.size(), e, channels, s, threshold, background, out.view());
    Result r;
    r.add(out, before);
    return r;
}

Result halves(std::size_t count, std::uint64_t seed) {
    std::vector<std::uint16_t> src(count);
    golden::Rng g(seed);
    for(std::size_t i = 0; i < count; ++i) src[i] = count == 65536 ? static_cast<std::uint16_t>(i) : static_cast<std::uint16_t>(g.next());
    std::vector<float> dst(count + 2, -1.0f);
    ip::halfToFloat(src.data(), dst.data() + 1, count);
    Result r;
    r.add(dst.data() + 1, count * sizeof(float));
    r.outsideChanged = dst.front() != -1.0f || dst.back() != -1.0f;
    return r;
}

Result quantized(Elem srcElem, Elem dstElem, std::size_t count, int offset, float scale, float zeroPoint, std::uint64_t seed) {
    golden::Rng g(seed);
    const std::size_t srcSize = ip::elemSize(srcElem), dstSize = ip::elemSize(dstElem);
    const float specials[] = {0.0f, -0.0f, HUGE_VALF, -HUGE_VALF, std::nanf(""), 1e-45f, 0.49999997f, 0.5f, 1.5f, -0.5f, 254.5f, 255.5f, 65535.5f, 3e38f};
    std::vector<std::uint8_t> src(offset + count * srcSize);
    for(std::size_t i = 0; i < count; ++i) {
        std::uint8_t* at = src.data() + offset + i * srcSize;
        const float tie = (static_cast<float>(g.below(70000)) - 100.0f + 0.5f - zeroPoint) * scale;
        const float f = g.below(4) == 0   ? specials[g.below(14)]
                        : g.below(2) == 0 ? tie
                                          : static_cast<float>(g.below(2000001) - 1000000) * 1e-6f * 300.0f * scale;
        if(srcElem == Elem::U8) {
            at[0] = static_cast<std::uint8_t>(count % 256 == 0 ? i : g.next());
        } else if(srcElem == Elem::F16) {
            const auto h = static_cast<std::uint16_t>(count == 65536 ? i : g.below(2) == 0 ? fp16_ieee_from_fp32_value(f) : g.next());
            std::memcpy(at, &h, 2);
        } else {
            std::memcpy(at, &f, 4);
        }
    }
    std::vector<std::uint8_t> dst(count * dstSize + 2 * golden::Plane::margin);
    golden::Rng guard(seed + 1);
    for(auto& b : dst) b = static_cast<std::uint8_t>(guard.next());
    const std::vector<std::uint8_t> before = dst;
    ip::quantize(src.data() + offset, count * srcSize, srcElem, scale, zeroPoint, dst.data() + golden::Plane::margin, count * dstSize, dstElem);
    Result r;
    r.add(dst.data() + golden::Plane::margin, count * dstSize);
    r.outsideChanged = !std::equal(dst.begin(), dst.begin() + golden::Plane::margin, before.begin())
                       || !std::equal(dst.end() - golden::Plane::margin, dst.end(), before.end() - golden::Plane::margin);
    return r;
}

enum class Shape { Gray, HwcInterleaved, HwcPlanar, ChwInterleaved, ChwPlanar };

Result toImage(Shape shape, bool bgr, int w, int h, int kind, std::uint64_t seed) {
    golden::Rng g(seed);
    const bool hwc = shape == Shape::HwcInterleaved || shape == Shape::HwcPlanar;
    const bool planar = shape == Shape::HwcPlanar || shape == Shape::ChwPlanar;
    const int channels = shape == Shape::Gray ? 1 : 3;
    const float specials[] = {0.0f, -0.0f, 1e-45f, -3e38f, 3e38f, 1.0f, std::nanf(""), HUGE_VALF, -HUGE_VALF};
    std::vector<float> src(static_cast<std::size_t>(w) * h * channels);
    for(auto& v : src) {
        v = kind == 0   ? static_cast<float>(g.below(2000001) - 1000000) * 1e-4f
            : kind == 1 ? 7.25f
            : kind == 2 ? specials[g.below(6)]
            : kind == 3 ? specials[g.below(9)]
                        : std::nanf("");
    }
    std::vector<std::uint8_t> dst(src.size() + 2 * golden::Plane::margin);
    golden::Rng guard(seed + 10);
    for(auto& b : dst) b = static_cast<std::uint8_t>(guard.next());
    const std::vector<std::uint8_t> before = dst;
    ip::tensorToImage(src.data(), src.size(), dst.data() + golden::Plane::margin, src.size(), channels, hwc, planar, !bgr);
    Result r;
    r.add(dst.data() + golden::Plane::margin, src.size());
    r.outsideChanged = !std::equal(dst.begin(), dst.begin() + golden::Plane::margin, before.begin())
                       || !std::equal(dst.end() - golden::Plane::margin, dst.end(), before.end() - golden::Plane::margin);
    return r;
}

std::vector<golden::Case> cases() {
    std::vector<golden::Case> out;
    const auto add = [&](const std::string& name, std::function<Result()> run) { out.push_back({"tensor.g/" + name, std::move(run)}); };
    const Layout layouts[] = {
        {"planar", false, 1, 0}, {"planar_pad", false, 1, 5}, {"interleaved", true, 1, 0}, {"interleaved_pad", true, 1, 3}, {"step2", false, 2, 0}};
    const struct {
        int w, h, c;
    } sizes[] = {{1, 1, 1}, {1, 2, 2}, {63, 2, 3}, {64, 1, 21}, {65, 3, 2}, {130, 2, 260}, {7, 5, 0}};
    const struct {
        Elem e;
        double thresholds[3];
    } types[] = {{Elem::U8, {0.0, 128.0, 255.0}},
                 {Elem::S8, {-128.0, 0.0, 100.0}},
                 {Elem::U16, {0.0, 30000.0, 65535.0}},
                 {Elem::S32, {0.0, -2000000000.0, 77.0}},
                 {Elem::F16, {-HUGE_VAL, 0.30001, std::nan("")}},
                 {Elem::F32, {0.0, 0.30000001, std::nan("")}},
                 {Elem::F64, {0.0, 1e300, std::nan("")}}};
    for(int ei = 0; ei < 7; ++ei) {
        const auto& t = types[ei];
        for(int li = 0; li < 5; ++li) {
            const auto& l = layouts[li];
            const auto& sz = sizes[(ei + li) % 7];
            const int ti = (ei + li) % 3;
            const std::uint64_t seed = 1 + ((ei * 5 + li) * 7 + (ei + li) % 7) * 3 + ti;
            const bool background = (seed % 2) == 1, ties = (seed % 3) == 0;
            const double thr = t.thresholds[ti];
            const std::string name = std::string(elemName(t.e)) + "/" + l.name + "/" + std::to_string(sz.w) + "x" + std::to_string(sz.h) + "x"
                                     + std::to_string(sz.c) + "/t" + std::to_string(ti) + (background ? "/bg" : "") + (ties ? "/ties" : "");
            add(name, [=] { return argmax(t.e, l, sz.w, sz.h, sz.c, background, thr, seed, ties); });
        }
        const int li = ei % 2 * 2;
        add(std::string("big/") + elemName(t.e) + "/" + layouts[li].name,
            [=] { return argmax(t.e, layouts[li], 512, 96, 21, li == 2, t.thresholds[1], 99, false); });
    }
    for(const std::size_t count : {1, 7, 8, 9, 15, 16, 17, 31, 33, 1000, 65536, 300000}) {
        add("half/" + std::to_string(count), [=] { return halves(count, count + 5); });
    }
    const struct {
        const char* name;
        Elem src, dst;
        std::size_t count;
        int offset;
        float scale, zeroPoint;
    } quants[] = {{"f32/u8/1", Elem::F32, Elem::U8, 1, 0, 0.0157f, 128.0f},
                  {"f32/u8/257", Elem::F32, Elem::U8, 257, 1, 0.0157f, 128.0f},
                  {"f32/u8/ties", Elem::F32, Elem::U8, 600, 2, 0.5f, 0.0f},
                  {"f32/u16/1000", Elem::F32, Elem::U16, 1000, 3, 0.0001f, 32768.0f},
                  {"f32/u8/big", Elem::F32, Elem::U8, 300000, 1, 0.0157f, 128.0f},
                  {"f16/u8/all", Elem::F16, Elem::U8, 65536, 1, 0.01f, 100.0f},
                  {"f16/u16/all", Elem::F16, Elem::U16, 65536, 0, 1.0f, 0.0f},
                  {"f16/u8/255", Elem::F16, Elem::U8, 255, 1, 0.0157f, 128.0f},
                  {"f16/u16/big", Elem::F16, Elem::U16, 300001, 1, 0.001f, 30000.0f},
                  {"u8/u16/257", Elem::U8, Elem::U16, 768, 0, 255 / 65535.0f, 0.0f},
                  {"u8/u16/affine", Elem::U8, Elem::U16, 300, 1, 0.5f, 3.0f},
                  {"u8/u16/rounded", Elem::U8, Elem::U16, 1001, 1, 0.3f, 7.0f},
                  {"u8/u16/clamped", Elem::U8, Elem::U16, 256, 0, 0.001f, 65000.0f}};
    const struct {
        const char* name;
        Shape shape;
        bool bgr;
        int w, h, kind;
    } images[] = {{"gray/1x1", Shape::Gray, true, 1, 1, 0},
                  {"gray/63x5", Shape::Gray, true, 63, 5, 0},
                  {"gray/equal", Shape::Gray, true, 9, 9, 1},
                  {"gray/specials", Shape::Gray, true, 33, 3, 2},
                  {"gray/nan", Shape::Gray, true, 5, 5, 4},
                  {"hwc/bgr/17x3", Shape::HwcInterleaved, true, 17, 3, 0},
                  {"hwc/rgb/65x7", Shape::HwcInterleaved, false, 65, 7, 0},
                  {"hwc/planar/rgb/33x4", Shape::HwcPlanar, false, 33, 4, 0},
                  {"chw/rgb/31x9", Shape::ChwInterleaved, false, 31, 9, 0},
                  {"chw/planar/rgb/16x16", Shape::ChwPlanar, false, 16, 16, 0},
                  {"chw/rgb/nan_inf", Shape::ChwInterleaved, false, 40, 6, 3},
                  {"chw/bgr/big", Shape::ChwInterleaved, true, 640, 360, 0},
                  {"hwc/planar/bgr/big", Shape::HwcPlanar, true, 640, 360, 0}};
    for(int ii = 0; ii < 13; ++ii) {
        const auto im = images[ii];
        add(std::string("image/") + im.name, [=] { return toImage(im.shape, im.bgr, im.w, im.h, im.kind, 60 + ii); });
    }
    for(int qi = 0; qi < 13; ++qi) {
        const auto q = quants[qi];
        add(std::string("quantize/") + q.name, [=] { return quantized(q.src, q.dst, q.count, q.offset, q.scale, q.zeroPoint, 40 + qi); });
    }
    return out;
}

}  // namespace

TEST_CASE("tensor golden hashes") {
    const auto failed = golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/tensor.tsv");
    for(const auto& f : failed) UNSCOPED_INFO(f);
    CHECK(failed.empty());
}

TEST_CASE("tensor argmax: first class wins a tie, a NaN never wins, 255 when no class is above the threshold") {
    const float scores[] = {0.5f, std::nanf(""), 0.1f, 0.5f, 0.1f, 0.15f, std::nanf(""), 0.2f, 0.1f};
    std::uint8_t mask[3] = {};
    const ip::TensorStrides s{3 * sizeof(float), 3 * sizeof(float) * 3, sizeof(float)};
    const auto view = ip::ImageView::wrap(mask, sizeof mask, 3, 1, 3, Elem::U8, 1);
    ip::tensorArgmax(reinterpret_cast<const std::uint8_t*>(scores), sizeof scores, Elem::F32, 3, s, 0.15, false, view);
    CHECK(int(mask[0]) == 0);
    CHECK(int(mask[1]) == 2);
    CHECK(int(mask[2]) == 255);
}

TEST_CASE("tensor quantize rejects a destination of another element count") {
    std::uint8_t src[8] = {}, dst[8] = {};
    CHECK_THROWS(ip::quantize(src, 8, Elem::F32, 1.0f, 0.0f, dst, 3, Elem::U8));
    CHECK_THROWS(ip::quantize(src, 8, Elem::F16, 1.0f, 0.0f, dst, 3, Elem::U16));
    CHECK_NOTHROW(ip::quantize(src, 8, Elem::F16, 1.0f, 0.0f, dst, 8, Elem::U16));
}

TEST_CASE("tensor argmax rejects a tensor that is too small for its strides") {
    std::uint8_t scores[8] = {}, mask[4] = {};
    const auto view = ip::ImageView::wrap(mask, sizeof mask, 4, 1, 4, Elem::U8, 1);
    CHECK_THROWS(ip::tensorArgmax(scores, sizeof scores, Elem::U8, 3, ip::TensorStrides{4, 4, 1}, 0.0, false, view));
    CHECK_NOTHROW(ip::tensorArgmax(scores, sizeof scores, Elem::U8, 2, ip::TensorStrides{4, 4, 1}, 0.0, false, view));
}
