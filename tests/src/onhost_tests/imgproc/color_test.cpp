#include "imgproc/Color.hpp"

#include <catch2/catch_all.hpp>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using dai::imgproc::Elem;
using golden::Plane;
using golden::Result;

struct Shape {
    int w, h, ch;
    Elem elem;
};

using Run = std::function<void(const std::vector<ip::ConstImageView>&, const std::vector<ip::ImageView>&)>;

golden::Case colorCase(const std::string& name, std::uint64_t seed, std::vector<Shape> in, std::vector<Shape> out, int pad, Run run) {
    return {"color.g/" + name, [seed, in, out, pad, run] {
                std::vector<Plane> inputs, outputs;
                std::vector<ip::ConstImageView> inViews;
                std::vector<ip::ImageView> outViews;
                for(const auto& s : in) {
                    inputs.emplace_back(s.w, s.h, s.ch, s.elem, pad * static_cast<int>(dai::imgproc::elemSize(s.elem)), seed * 7 + inputs.size());
                    golden::fillNoise(inputs.back(), seed * 3 + inputs.size());
                }
                for(const auto& s : out)
                    outputs.emplace_back(s.w, s.h, s.ch, s.elem, pad / 2 * static_cast<int>(dai::imgproc::elemSize(s.elem)), seed * 11 + outputs.size());
                for(const auto& p : inputs) inViews.push_back(p.view());
                for(auto& p : outputs) outViews.push_back(p.view());
                std::vector<std::vector<std::uint8_t>> before;
                for(const auto& p : outputs) before.push_back(p.outside());
                run(inViews, outViews);
                Result r;
                for(std::size_t k = 0; k < outputs.size(); ++k) r.add(outputs[k], before[k]);
                return r;
            }};
}

std::string size(int w, int h) {
    return std::to_string(w) + "x" + std::to_string(h);
}

std::vector<golden::Case> cases() {
    std::vector<golden::Case> out;
    std::uint64_t seed = 1;
    const auto add = [&](const std::string& name, std::vector<Shape> in, std::vector<Shape> outs, int pad, Run run) {
        out.push_back(colorCase(name, seed++, std::move(in), std::move(outs), pad, std::move(run)));
    };
    enum Out { Bgr, Rgb, Gray, PlanesBgr, PlanesRgb };
    const char* outNames[] = {"bgr", "rgb", "gray", "planes-bgr", "planes-rgb"};
    const auto outputs = [](Out o, int w, int h) {
        if(o == Gray) return std::vector<Shape>{{w, h, 1, Elem::U8}};
        if(o == PlanesBgr || o == PlanesRgb) return std::vector<Shape>{{w, h, 1, Elem::U8}, {w, h, 1, Elem::U8}, {w, h, 1, Elem::U8}};
        return std::vector<Shape>{{w, h, 3, Elem::U8}};
    };
    const auto order = [](Out o) { return o == Rgb || o == PlanesRgb ? ip::ChannelOrder::RGB : ip::ChannelOrder::BGR; };
    const struct {
        bool nv21;
        Out o;
        int w, h;
    } sp[] = {{false, Bgr, 70, 6},
              {false, Rgb, 70, 6},
              {false, Gray, 70, 6},
              {false, PlanesBgr, 70, 6},
              {false, PlanesRgb, 70, 6},
              {true, Bgr, 70, 6},
              {true, Rgb, 70, 6},
              {true, Gray, 70, 6},
              {false, Bgr, 2, 2},
              {false, Rgb, 1280, 720}};
    for(const auto& c : sp)
        add(std::string("yuv/") + (c.nv21 ? "nv21-" : "nv12-") + outNames[c.o] + "/" + size(c.w, c.h),
            {{c.w, c.h, 1, Elem::U8}, {c.w / 2, c.h / 2, 2, Elem::U8}},
            outputs(c.o, c.w, c.h),
            9,
            [c, order](const auto& i, const auto& o) {
                if(c.o == PlanesBgr || c.o == PlanesRgb)
                    ip::yuv420spToBgr(i[0], i[1], {o[0], o[1], o[2]}, c.nv21 ? ip::ChromaOrder::VU : ip::ChromaOrder::UV, order(c.o));
                else
                    ip::yuv420spToBgr(i[0], i[1], {o[0]}, c.nv21 ? ip::ChromaOrder::VU : ip::ChromaOrder::UV, order(c.o));
            });
    for(const Out o : {Bgr, Rgb, Gray}) {
        add(std::string("yuv/i420-") + outNames[o] + "/70x6",
            {{70, 6, 1, Elem::U8}, {35, 3, 1, Elem::U8}, {35, 3, 1, Elem::U8}},
            outputs(o, 70, 6),
            9,
            [o, order](const auto& i, const auto& d) { ip::yuv420pToBgr(i[0], i[1], i[2], {d[0]}, order(o)); });
        add(std::string("yuv/yuyv-") + outNames[o] + "/70x3", {{70, 3, 2, Elem::U8}}, outputs(o, 70, 3), 9, [o, order](const auto& i, const auto& d) {
            ip::yuyvToBgr(i[0], {d[0]}, order(o));
        });
    }
    const struct {
        const char* name;
        int w, h;
    } toYuv[] = {{"nv12", 70, 6}, {"nv21", 70, 6}, {"i420", 70, 6}, {"yuyv", 70, 6}, {"nv12", 2, 2}, {"i420", 1280, 720}};
    for(const auto& t : toYuv) {
        const std::string f = t.name;
        std::vector<Shape> outs{{t.w, t.h, f == "yuyv" ? 2 : 1, Elem::U8}};
        if(f == "nv12" || f == "nv21") outs.push_back({t.w / 2, t.h / 2, 2, Elem::U8});
        if(f == "i420") outs.insert(outs.end(), {{t.w / 2, t.h / 2, 1, Elem::U8}, {t.w / 2, t.h / 2, 1, Elem::U8}});
        add("to_yuv/" + f + "/" + size(t.w, t.h), {{t.w, t.h, 3, Elem::U8}}, outs, 9, [f](const auto& i, const auto& o) {
            if(f == "yuyv") ip::bgrToYuyv(i[0], o[0]);
            if(f == "i420") ip::bgrToYuv420p(i[0], o[0], o[1], o[2]);
            if(f == "nv12" || f == "nv21") ip::bgrToYuv420sp(i[0], o[0], o[1], f == "nv21" ? ip::ChromaOrder::VU : ip::ChromaOrder::UV);
        });
    }
    const struct {
        const char* name;
        int ch;
        Elem elem;
        ip::ChannelOrder order;
    } grays[] = {{"bgr", 3, Elem::U8, ip::ChannelOrder::BGR},
                 {"rgb", 3, Elem::U8, ip::ChannelOrder::RGB},
                 {"bgra", 4, Elem::U8, ip::ChannelOrder::BGR},
                 {"bgr-u16", 3, Elem::U16, ip::ChannelOrder::BGR}};
    for(const auto& g : grays)
        add(std::string("gray/") + g.name + "/67x3", {{67, 3, g.ch, g.elem}}, {{67, 3, 1, g.elem}}, 9, [g](const auto& i, const auto& o) {
            ip::bgrToGray(i[0], o[0], g.order);
        });
    for(const auto po : {ip::ChannelOrder::BGR, ip::ChannelOrder::RGB})
        add(std::string("gray/planar-") + (po == ip::ChannelOrder::RGB ? "rgb" : "bgr") + "/67x3",
            {{67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}},
            {{67, 3, 1, Elem::U8}},
            9,
            [po](const auto& i, const auto& o) { ip::planarToGray(i[0], i[1], i[2], o[0], po); });
    const auto move = [&](const std::string& name, std::vector<Shape> in, std::vector<Shape> outs, int pad, Run run) {
        const std::string full = "move/" + name + "/" + size(outs[0].w, outs[0].h);
        add(full, std::move(in), std::move(outs), pad, std::move(run));
    };
    const auto copy = [](const auto& i, const auto& o) { ip::copy(i[0], o[0]); };
    move("copy-u8c3", {{67, 3, 3, Elem::U8}}, {{67, 3, 3, Elem::U8}}, 9, copy);
    move("copy-u16c1", {{67, 3, 1, Elem::U16}}, {{67, 3, 1, Elem::U16}}, 9, copy);
    move("copy-f32c2", {{67, 3, 2, Elem::F32}}, {{67, 3, 2, Elem::F32}}, 9, copy);
    move("copy-u8c3-tight", {{1280, 720, 3, Elem::U8}}, {{1280, 720, 3, Elem::U8}}, 0, copy);
    move("flip-u8c1", {{67, 3, 1, Elem::U8}}, {{67, 3, 1, Elem::U8}}, 9, [](const auto& i, const auto& o) { ip::flipVertical(i[0], o[0]); });
    const auto swap = [](const auto& i, const auto& o) { ip::swapRb(i[0], o[0]); };
    move("swap-u8c3", {{67, 3, 3, Elem::U8}}, {{67, 3, 3, Elem::U8}}, 9, swap);
    move("swap-u8c3", {{1, 1, 3, Elem::U8}}, {{1, 1, 3, Elem::U8}}, 9, swap);
    move("swap-u8c3-tight", {{1280, 720, 3, Elem::U8}}, {{1280, 720, 3, Elem::U8}}, 0, swap);
    move("split-u8c3", {{67, 3, 3, Elem::U8}}, {{67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}}, 9, [](const auto& i, const auto& o) {
        ip::split(i[0], {o[0], o[1], o[2]});
    });
    for(const Elem e : {Elem::U8, Elem::F32})
        move(std::string("split-") + (e == Elem::U8 ? "u8" : "f32") + "c2",
             {{67, 3, 2, e}},
             {{67, 3, 1, e}, {67, 3, 1, e}},
             9,
             [](const auto& i, const auto& o) { ip::split(i[0], {o[0], o[1]}); });
    for(const Elem e : {Elem::U8, Elem::F16})
        move(std::string("merge-") + (e == Elem::U8 ? "u8" : "f16") + "c3",
             {{67, 3, 1, e}, {67, 3, 1, e}, {67, 3, 1, e}},
             {{67, 3, 3, e}},
             9,
             [](const auto& i, const auto& o) { ip::merge({i[0], i[1], i[2]}, o[0]); });
    move("merge-u8c2", {{67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}}, {{67, 3, 2, Elem::U8}}, 9, [](const auto& i, const auto& o) {
        ip::merge({i[0], i[1]}, o[0]);
    });
    move("merge-reversed-f16c3",
         {{67, 3, 1, Elem::F16}, {67, 3, 1, Elem::F16}, {67, 3, 1, Elem::F16}},
         {{67, 3, 3, Elem::F16}},
         9,
         [](const auto& i, const auto& o) {
             const int map[] = {2, 1, 0};
             ip::moveChannels(i.data(), 3, o.data(), 1, map);
         });
    move(
        "first-3-planes-u8c4", {{67, 3, 4, Elem::U8}}, {{67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}, {67, 3, 1, Elem::U8}}, 9, [](const auto& i, const auto& o) {
            const int map[] = {0, 1, 2};
            ip::moveChannels(i.data(), 1, o.data(), 3, map);
        });
    move("drop-alpha-u8", {{67, 3, 4, Elem::U8}}, {{67, 3, 3, Elem::U8}}, 9, [](const auto& i, const auto& o) { ip::dropAlpha(i[0], o[0]); });
    move("gray-to-bgr-u8", {{67, 3, 1, Elem::U8}}, {{67, 3, 3, Elem::U8}}, 9, [](const auto& i, const auto& o) { ip::grayToBgr(i[0], o[0]); });
    return out;
}

}  // namespace

TEST_CASE("color: conversions and channel moves equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][color]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/color.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("color: forms without a caller throw with the function name", "[imgproc][color]") {
    using Catch::Matchers::ContainsSubstring;
    Plane y(8, 2, 1, Elem::U8, 0, 1), uv(4, 1, 2, Elem::U8, 0, 2), bgr(8, 2, 3, Elem::U8, 0, 3), bgra(8, 2, 4, Elem::U8, 0, 4), odd(7, 2, 3, Elem::U8, 0, 5);
    REQUIRE_THROWS_WITH(ip::swapRb(bgra.view(), bgra.view()), ContainsSubstring("swapRb: wrong channel count"));
    REQUIRE_THROWS_WITH(ip::swapRb(bgr.view(), bgr.view()), ContainsSubstring("swapRb"));
    REQUIRE_THROWS_WITH(ip::yuv420spToBgr(y.view(), uv.view(), {odd.view()}), ContainsSubstring("yuv420spToBgr"));
    REQUIRE_THROWS_WITH(ip::copy(bgr.view(), bgra.view()), ContainsSubstring("copy: wrong channel count"));
}
