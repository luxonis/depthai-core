#include "imgproc/Lut.hpp"

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstring>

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

Plane noise(int w, int h, int ch, Elem e, std::uint64_t seed) {
    Plane p(w, h, ch, e, 3 * static_cast<int>(dai::imgproc::elemSize(e)), seed * 7 + 1);
    golden::fillNoise(p, seed);
    return p;
}

Plane depth(int w, int h, Elem e, std::uint64_t seed, bool allInvalid) {
    Plane p = noise(w, h, 1, e, seed);
    golden::Rng g(seed + 1);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x) {
            const int k = g.below(16), mm = allInvalid || k == 0 ? 0 : 300 + g.below(8000);
            const double v = k == 1 ? std::nan("") : k == 2 ? -HUGE_VAL : k == 3 ? -3.5 : mm + g.below(4) * 0.25;
            std::uint8_t* at = p.row(y) + dai::imgproc::elemSize(e) * static_cast<std::size_t>(x);
            if(e == Elem::U8) *at = static_cast<std::uint8_t>(mm / 40);
            if(e == Elem::U16) {
                const auto u = static_cast<std::uint16_t>(mm);
                std::memcpy(at, &u, 2);
            }
            if(e == Elem::S16) {
                const auto s = static_cast<std::int16_t>(k == 3 ? -mm : mm);
                std::memcpy(at, &s, 2);
            }
            if(e == Elem::S32) {
                const std::int32_t s = k == 3 ? -mm : mm * 1000;
                std::memcpy(at, &s, 4);
            }
            if(e == Elem::F32) {
                const float f = allInvalid ? 0.0f : static_cast<float>(v);
                std::memcpy(at, &f, 4);
            }
            if(e == Elem::F64) {
                const double d = allInvalid ? 0.0 : v;
                std::memcpy(at, &d, 8);
            }
        }
    return p;
}

Result result(const Plane& p, const std::vector<std::uint8_t>& before) {
    Result r;
    r.add(p, before);
    return r;
}

std::vector<golden::Case> cases() {
    std::vector<golden::Case> out;
    const auto add = [&](const std::string& name, std::function<Result()> run) { out.push_back({"lut.g/" + name, std::move(run)}); };
    const struct {
        int ch, w, h;
    } tables[] = {{1, 67, 3}, {1, 1, 1}, {3, 67, 3}, {3, 1280, 720}};
    std::uint64_t seed = 1;
    for(const auto& t : tables) {
        add("table/u8c" + std::to_string(t.ch) + "/" + std::to_string(t.w) + "x" + std::to_string(t.h), [t, seed] {
            const Plane in = noise(t.w, t.h, 1, Elem::U8, seed);
            Plane o(t.w, t.h, t.ch, Elem::U8, 5, seed * 7 + 2);
            const auto before = o.outside();
            golden::Rng g(seed + 2);
            std::vector<std::uint8_t> table(256 * static_cast<std::size_t>(t.ch));
            for(auto& v : table) v = static_cast<std::uint8_t>(g.next());
            ip::lut(in.view(), o.view(), table.data(), table.size());
            return result(o, before);
        });
        ++seed;
    }
    for(const auto& [map, order] : {std::pair<int, ip::ChannelOrder>{2, ip::ChannelOrder::BGR},
                                    {2, ip::ChannelOrder::RGB},
                                    {0, ip::ChannelOrder::BGR},
                                    {21, ip::ChannelOrder::BGR},
                                    {20, ip::ChannelOrder::RGB}})
        add("colormap/" + std::to_string(map) + (order == ip::ChannelOrder::RGB ? "-rgb" : "-bgr"), [map = map, order = order] {
            const Plane in = noise(64, 4, 1, Elem::U8, 10);
            Plane o(64, 4, 3, Elem::U8, 5, 11);
            const auto before = o.outside();
            ip::applyColorMap(in.view(), o.view(), map, order);
            return result(o, before);
        });
    const struct {
        const char* name;
        Elem elem;
        float minDepth, maxDepth;
        int map;
        bool log, allInvalid;
        int w, h;
    } depths[] = {{"u16-auto", Elem::U16, 0, 0, 2, false, false, 67, 5},
                  {"u16-auto-log", Elem::U16, 0, 0, 2, true, false, 67, 5},
                  {"u16-fixed", Elem::U16, 300, 6000, 2, false, false, 67, 5},
                  {"u16-fixed-log", Elem::U16, 300, 6000, 11, true, false, 67, 5},
                  {"u8-auto", Elem::U8, 0, 0, 2, false, false, 67, 5},
                  {"s8-auto", Elem::S8, 0, 0, 2, false, false, 67, 5},
                  {"s16-fixed", Elem::S16, 300, 6000, 2, false, false, 67, 5},
                  {"s32-auto", Elem::S32, 0, 0, 2, false, false, 67, 5},
                  {"f16-auto", Elem::F16, 0, 0, 2, false, false, 67, 5},
                  {"f32-auto", Elem::F32, 0, 0, 2, false, false, 67, 5},
                  {"f32-fixed-log", Elem::F32, 300, 6000, 2, true, false, 67, 5},
                  {"f64-fixed", Elem::F64, 2.5f, 3.75f, 2, false, false, 67, 5},
                  {"u16-empty-range", Elem::U16, 1000, 1000, 2, false, false, 23, 3},
                  {"u16-unknown-map", Elem::U16, 0, 0, 22, false, false, 23, 3},
                  {"u16-all-invalid", Elem::U16, 0, 0, 2, false, true, 23, 3},
                  {"f32-all-invalid", Elem::F32, 0, 0, 2, false, true, 23, 3},
                  {"u16-auto-large", Elem::U16, 0, 0, 2, false, false, 1280, 720}};
    seed = 20;
    for(const auto& d : depths) {
        add("colorize/" + std::string(d.name), [d, seed] {
            const Plane in = depth(d.w, d.h, d.elem, seed, d.allInvalid);
            Plane o(d.w, d.h, 3, Elem::U8, 5, seed * 7 + 2);
            const auto before = o.outside();
            ip::DepthColorizer colorizer;
            colorizer.colorize(in.view(), o.view(), d.minDepth, d.maxDepth, d.map, d.log);
            colorizer.colorize(in.view(), o.view(), d.minDepth, d.maxDepth, d.map, d.log);
            return result(o, before);
        });
        ++seed;
    }
    return out;
}

}  // namespace

TEST_CASE("lut: tables, colour maps and colorizeDepthFrame equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][lut]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/lut.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("lut: depths far behind a very narrow range get the farthest color", "[imgproc][lut]") {
    const std::uint16_t depths[4] = {500, 1000, 1001, 65535};
    const float floatDepths[4] = {500, 1000, 1001, 65535};
    const bool asFloat = GENERATE(false, true);
    const auto src = asFloat ? ip::ConstImageView::wrap(floatDepths, sizeof floatDepths, 4, 1, sizeof floatDepths, Elem::F32, 1)
                             : ip::ConstImageView::wrap(depths, sizeof depths, 4, 1, sizeof depths, Elem::U16, 1);
    std::uint8_t colors[4][3];
    ip::DepthColorizer().colorize(src, ip::ImageView::wrap(colors, sizeof colors, 4, 1, sizeof colors, Elem::U8, 3), 1000, 1000.005f, 2, false);
    CAPTURE(asFloat);
    CHECK(std::equal(colors[2], colors[2] + 3, colors[3]));
    CHECK_FALSE(std::equal(colors[1], colors[1] + 3, colors[3]));
}

TEST_CASE("lut: forms without a caller throw with the function name", "[imgproc][lut]") {
    using Catch::Matchers::ContainsSubstring;
    Plane u16(8, 2, 1, Elem::U16, 0, 1), u8(8, 2, 1, Elem::U8, 0, 2), u8x3(8, 2, 3, Elem::U8, 0, 3);
    const std::vector<std::uint8_t> table(256);
    REQUIRE_THROWS_WITH(ip::lut(u16.view(), u8.view(), table.data(), table.size()), ContainsSubstring("lut: wrong element type"));
    REQUIRE_THROWS_WITH(ip::lut(u8.view(), u8x3.view(), table.data(), table.size()), ContainsSubstring("lut"));
    REQUIRE_THROWS_WITH(ip::applyColorMap(u8.view(), u8x3.view(), 22), ContainsSubstring("applyColorMap"));
}
