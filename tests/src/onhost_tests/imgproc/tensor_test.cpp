#include "imgproc/Tensor.hpp"

#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>
#include <limits>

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

TEST_CASE("tensor argmax rejects a tensor that is too small for its strides") {
    std::uint8_t scores[8] = {}, mask[4] = {};
    const auto view = ip::ImageView::wrap(mask, sizeof mask, 4, 1, 4, Elem::U8, 1);
    CHECK_THROWS(ip::tensorArgmax(scores, sizeof scores, Elem::U8, 3, ip::TensorStrides{4, 4, 1}, 0.0, false, view));
    CHECK_NOTHROW(ip::tensorArgmax(scores, sizeof scores, Elem::U8, 2, ip::TensorStrides{4, 4, 1}, 0.0, false, view));
}
