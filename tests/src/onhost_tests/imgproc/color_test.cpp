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

std::vector<Shape> inputShapes(const std::string& in, int w, int h) {
    if(in.rfind("planes", 0) == 0) return {{w, h, 1, Elem::U8}, {w, h, 1, Elem::U8}, {w, h, 1, Elem::U8}};
    return {{w, h, 3, Elem::U8}};
}

std::vector<Shape> yuvShapes(const std::string& f, int w, int h) {
    if(f == "i420") return {{w, h, 1, Elem::U8}, {w / 2, h / 2, 1, Elem::U8}, {w / 2, h / 2, 1, Elem::U8}};
    return {{w, h, 1, Elem::U8}, {w / 2, h / 2, 2, Elem::U8}};
}

template <typename In, typename Out>
void toYuv420(const std::string& in, const std::string& f, const In& i, const Out& o) {
    const auto order = in == "rgb" || in == "planes-rgb" ? ip::ChannelOrder::RGB : ip::ChannelOrder::BGR;
    const auto chroma = f == "nv21" ? ip::ChromaOrder::VU : ip::ChromaOrder::UV;
    const bool planes = in.rfind("planes", 0) == 0;
    if(f == "i420" && planes) ip::bgrToYuv420p({i[0], i[1], i[2]}, o[0], o[1], o[2], order);
    if(f == "i420" && !planes) ip::bgrToYuv420p({i[0]}, o[0], o[1], o[2], order);
    if(f != "i420" && planes) ip::bgrToYuv420sp({i[0], i[1], i[2]}, o[0], o[1], chroma, order);
    if(f != "i420" && !planes) ip::bgrToYuv420sp({i[0]}, o[0], o[1], chroma, order);
}

template <typename In, typename Out>
void fromYuv420(const std::string& f, const In& i, const Out& o, ip::ChannelOrder order) {
    const auto chroma = f == "nv21" ? ip::ChromaOrder::VU : ip::ChromaOrder::UV;
    if(f == "i420" && o.size() == 3) ip::yuv420pToBgr(i[0], i[1], i[2], {o[0], o[1], o[2]}, order);
    if(f == "i420" && o.size() == 1) ip::yuv420pToBgr(i[0], i[1], i[2], {o[0]}, order);
    if(f != "i420" && o.size() == 3) ip::yuv420spToBgr(i[0], i[1], {o[0], o[1], o[2]}, chroma, order);
    if(f != "i420" && o.size() == 1) ip::yuv420spToBgr(i[0], i[1], {o[0]}, chroma, order);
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
            if(f == "i420") ip::bgrToYuv420p({i[0]}, o[0], o[1], o[2]);
            if(f == "nv12" || f == "nv21") ip::bgrToYuv420sp({i[0]}, o[0], o[1], f == "nv21" ? ip::ChromaOrder::VU : ip::ChromaOrder::UV);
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
    const struct {
        const char* in;
        const char* f;
        int w, h;
    } toYuvForms[] = {{"rgb", "nv12", 70, 6},
                      {"rgb", "i420", 70, 6},
                      {"planes-bgr", "nv12", 70, 6},
                      {"planes-bgr", "i420", 70, 6},
                      {"planes-rgb", "nv12", 70, 6},
                      {"planes-rgb", "i420", 70, 6},
                      {"bgr", "nv12", 69, 5},
                      {"planes-rgb", "i420", 69, 5},
                      {"rgb", "nv21", 3, 3}};
    for(const auto& t : toYuvForms) {
        const std::string in = t.in, f = t.f;
        add("to_yuv/" + in + "-" + f + "/" + size(t.w, t.h), inputShapes(in, t.w, t.h), yuvShapes(f, t.w, t.h), 9, [in, f](const auto& i, const auto& o) {
            toYuv420(in, f, i, o);
        });
    }
    const struct {
        const char* f;
        Out o;
        int w, h;
    } oddYuv[] = {{"nv12", Bgr, 69, 5}, {"i420", PlanesRgb, 69, 5}, {"nv21", Gray, 3, 3}};
    for(const auto& c : oddYuv) {
        const std::string f = c.f;
        add("yuv/" + f + "-" + outNames[c.o] + "/" + size(c.w, c.h),
            yuvShapes(f, c.w, c.h),
            outputs(c.o, c.w, c.h),
            9,
            [f, c, order](const auto& i, const auto& o) { fromYuv420(f, i, o, order(c.o)); });
    }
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

namespace {

std::vector<Plane> planes(const std::vector<Shape>& shapes, std::uint64_t seed) {
    std::vector<Plane> out;
    for(const auto& s : shapes) {
        out.emplace_back(s.w, s.h, s.ch, s.elem, 9, seed + out.size());
        golden::fillNoise(out.back(), seed * 3 + out.size());
    }
    return out;
}

Plane extend(const Plane& p, int w, int h) {
    Plane e(w, h, p.channels, p.elem, 9, 5);
    const auto px = static_cast<std::size_t>(p.channels);
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x) std::copy_n(p.row(std::min(y, p.height - 1)) + std::min(x, p.width - 1) * px, px, e.row(y) + x * px);
    return e;
}

bool sameTopLeft(const Plane& small, const Plane& big) {
    for(int y = 0; y < small.height; ++y)
        if(!std::equal(small.row(y), small.row(y) + small.rowBytes(), big.row(y))) return false;
    return true;
}

template <typename T>
std::vector<T> views(std::vector<Plane>& p) {
    std::vector<T> out;
    for(auto& q : p) out.push_back(q.view());
    return out;
}

}  // namespace

TEST_CASE("color: RGB order and planar inputs give the bytes of interleaved BGR", "[imgproc][color]") {
    const auto f = GENERATE(as<std::string>{}, "nv12", "nv21", "i420");
    const auto in = GENERATE(as<std::string>{}, "rgb", "planes-bgr", "planes-rgb");
    const auto wh = GENERATE(std::make_pair(70, 6), std::make_pair(69, 5), std::make_pair(2, 2));
    auto bgr = planes({{wh.first, wh.second, 3, Elem::U8}}, 11);
    auto expected = planes(yuvShapes(f, wh.first, wh.second), 21);
    auto actual = planes(yuvShapes(f, wh.first, wh.second), 31);
    toYuv420("bgr", f, views<ip::ConstImageView>(bgr), views<ip::ImageView>(expected));
    auto source = planes(inputShapes(in, wh.first, wh.second), 41);
    auto sourceViews = views<ip::ImageView>(source);
    if(in == "rgb") ip::swapRb(bgr[0].view(), sourceViews[0]);
    if(in == "planes-bgr") ip::split(bgr[0].view(), {sourceViews[0], sourceViews[1], sourceViews[2]});
    if(in == "planes-rgb") ip::split(bgr[0].view(), {sourceViews[2], sourceViews[1], sourceViews[0]});
    toYuv420(in, f, views<ip::ConstImageView>(source), views<ip::ImageView>(actual));
    for(std::size_t k = 0; k < actual.size(); ++k) REQUIRE(sameTopLeft(actual[k], expected[k]));
}

TEST_CASE("color: odd sizes equal the even frame with the last column and row repeated", "[imgproc][color]") {
    const auto f = GENERATE(as<std::string>{}, "nv12", "nv21", "i420");
    const auto wh = GENERATE(std::make_pair(69, 5), std::make_pair(3, 3), std::make_pair(35, 2), std::make_pair(2, 7));
    const int w = wh.first, h = wh.second, W = w + w % 2, H = h + h % 2;
    SECTION("to YUV") {
        const auto in = GENERATE(as<std::string>{}, "bgr", "rgb", "planes-rgb");
        auto src = planes(inputShapes(in, w, h), 51);
        std::vector<Plane> big;
        for(const auto& p : src) big.push_back(extend(p, W, H));
        auto odd = planes(yuvShapes(f, w, h), 61);
        auto even = planes(yuvShapes(f, W, H), 71);
        toYuv420(in, f, views<ip::ConstImageView>(src), views<ip::ImageView>(odd));
        toYuv420(in, f, views<ip::ConstImageView>(big), views<ip::ImageView>(even));
        for(std::size_t k = 0; k < odd.size(); ++k) REQUIRE(sameTopLeft(odd[k], even[k]));
    }
    SECTION("from YUV") {
        const int outs = GENERATE(1, 3);
        const int ch = GENERATE(1, 3);
        if(outs == 3 && ch == 3) return;
        auto src = planes(yuvShapes(f, w, h), 81);
        std::vector<Plane> big{extend(src[0], W, H)};
        for(std::size_t k = 1; k < src.size(); ++k) big.push_back(extend(src[k], W / 2, H / 2));
        std::vector<Shape> shapes(static_cast<std::size_t>(outs), Shape{w, h, ch, Elem::U8});
        std::vector<Shape> bigShapes(static_cast<std::size_t>(outs), Shape{W, H, ch, Elem::U8});
        auto odd = planes(shapes, 91);
        auto even = planes(bigShapes, 101);
        fromYuv420(f, views<ip::ConstImageView>(src), views<ip::ImageView>(odd), ip::ChannelOrder::RGB);
        fromYuv420(f, views<ip::ConstImageView>(big), views<ip::ImageView>(even), ip::ChannelOrder::RGB);
        for(std::size_t k = 0; k < odd.size(); ++k) REQUIRE(sameTopLeft(odd[k], even[k]));
    }
    SECTION("to YUV with ceil chroma") {
        const auto in = GENERATE(as<std::string>{}, "bgr", "rgb", "planes-rgb");
        auto src = planes(inputShapes(in, w, h), 111);
        std::vector<Plane> big;
        for(const auto& p : src) big.push_back(extend(p, W, H));
        std::vector<Shape> ceilShapes{{w, h, 1, Elem::U8}};
        if(f == "i420") {
            ceilShapes.push_back({W / 2, H / 2, 1, Elem::U8});
            ceilShapes.push_back({W / 2, H / 2, 1, Elem::U8});
        } else {
            ceilShapes.push_back({W / 2, H / 2, 2, Elem::U8});
        }
        auto odd = planes(ceilShapes, 121);
        auto even = planes(yuvShapes(f, W, H), 131);
        toYuv420(in, f, views<ip::ConstImageView>(src), views<ip::ImageView>(odd));
        toYuv420(in, f, views<ip::ConstImageView>(big), views<ip::ImageView>(even));
        REQUIRE(sameTopLeft(odd[0], even[0]));
        for(std::size_t k = 1; k < odd.size(); ++k) REQUIRE(sameTopLeft(odd[k], even[k]));
    }
}

TEST_CASE("color: swapRb matches scalar RGB/BGR swap across SIMD boundary widths", "[imgproc][color]") {
    for(const int w : {1, 5, 15, 16, 17, 31, 32, 33, 48, 63, 64, 65, 97}) {
        Plane src(w, 3, 3, Elem::U8, 7, static_cast<std::uint64_t>(w));
        golden::fillNoise(src, static_cast<std::uint64_t>(w) * 19 + 3);
        Plane dst(w, 3, 3, Elem::U8, 5, static_cast<std::uint64_t>(w) + 100);
        const auto outside = dst.outside();
        ip::swapRb(static_cast<const Plane&>(src).view(), dst.view());
        REQUIRE(dst.outside() == outside);
        for(int y = 0; y < 3; ++y) {
            const auto* s = src.row(y);
            const auto* d = dst.row(y);
            for(int x = 0; x < w; ++x) {
                REQUIRE(d[3 * x] == s[3 * x + 2]);
                REQUIRE(d[3 * x + 1] == s[3 * x + 1]);
                REQUIRE(d[3 * x + 2] == s[3 * x]);
            }
        }
    }
}

TEST_CASE("color: yuv420spFullRangeToBgr equals the full-range BT.601 formula", "[imgproc][color]") {
    const int w = 37, h = 5;
    Plane y(w, h, 1, Elem::U8, 7, 1);
    Plane uv((w + 1) / 2, (h + 1) / 2, 2, Elem::U8, 9, 2);
    golden::fillNoise(y, 3);
    golden::fillNoise(uv, 4);
    for(const auto order : {ip::ChannelOrder::BGR, ip::ChannelOrder::RGB}) {
        Plane dst(w, h, 3, Elem::U8, 5, 5);
        const auto outside = dst.outside();
        ip::yuv420spFullRangeToBgr(static_cast<const Plane&>(y).view(), static_cast<const Plane&>(uv).view(), dst.view(), order);
        REQUIRE(dst.outside() == outside);
        const int ri = order == ip::ChannelOrder::RGB ? 0 : 2;
        for(int r = 0; r < h; ++r) {
            for(int x = 0; x < w; ++x) {
                const int l = y.row(r)[x];
                const int u = uv.row(r / 2)[2 * (x / 2)] - 128;
                const int v = uv.row(r / 2)[2 * (x / 2) + 1] - 128;
                const auto sat = [](int c) { return std::clamp(c, 0, 255); };
                const auto* d = dst.row(r) + 3 * x;
                REQUIRE(d[ri] == sat(l + ((359 * v + 128) >> 8)));
                REQUIRE(d[1] == sat(l + ((-88 * u - 183 * v + 128) >> 8)));
                REQUIRE(d[2 - ri] == sat(l + ((454 * u + 128) >> 8)));
            }
        }
    }
}
