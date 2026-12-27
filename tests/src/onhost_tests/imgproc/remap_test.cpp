#include "imgproc/Remap.hpp"

#include <catch2/catch_all.hpp>
#include <limits>
#include <string>
#include <vector>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using ip::Elem;

enum class Kernel { Convert, ConvertXY, Gather, GatherPlanes, Compose, Half, Linear, Cubic };

struct Params {
    Kernel kernel;
    Elem elem;
    int cn, sw, sh, dw, dh;
    bool special = false;
    ip::Border border = ip::Border::Constant;

    std::string name() const {
        static const char* kernels[] = {"convert", "convert_xy", "gather", "gather_planes", "compose", "half", "linear", "cubic"};
        static const char* elems[] = {"u8", "s8", "u16", "s16", "f16", "s32", "f32", "f64"};
        return std::string("remap/") + kernels[static_cast<int>(kernel)] + "/" + elems[static_cast<int>(elem)] + "c" + std::to_string(cn) + "/"
               + std::to_string(sw) + "x" + std::to_string(sh) + "-" + std::to_string(dw) + "x" + std::to_string(dh) + (special ? "/special" : "") + "/b"
               + std::to_string(static_cast<int>(border));
    }
};

float coordinate(const Params& p, int x, int y, bool vertical) {
    if(p.special && (x * 7 + y * 13) % 29 == 0) {
        const float values[] = {
            std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity(), -1e9f, 40000.0f, -0.49f, 2.5f, -1.0f / 64, 1.5f / 32};
        return values[(x + 2 * y + vertical) % 8];
    }
    const float fx = static_cast<float>(x), fy = static_cast<float>(y);
    return vertical ? -1.5f + 0.17f * fx + static_cast<float>(p.sh) / static_cast<float>(p.dh) * 1.1f * fy
                    : -2.25f + static_cast<float>(p.sw) / static_cast<float>(p.dw) * 1.08f * fx - 0.13f * fy;
}

void fillMap(golden::Plane& m, const Params& p, int channel) {
    for(int y = 0; y < m.height; ++y)
        for(int x = 0; x < m.width; ++x)
            for(int c = 0; c < m.channels; ++c) reinterpret_cast<float*>(m.row(y))[x * m.channels + c] = coordinate(p, x, y, channel + c == 1);
}

golden::Result run(const Params& p) {
    golden::Plane src(p.sw, p.sh, p.cn, p.elem, 3 * static_cast<int>(ip::elemSize(p.elem)) * p.cn, 1);
    golden::Plane dst(p.dw, p.dh, p.cn, p.elem, 0, 2), mx(p.dw, p.dh, 1, Elem::F32, 4, 3), my(p.dw, p.dh, 1, Elem::F32, 0, 4);
    if(p.elem == Elem::U8 || p.elem == Elem::U16)
        golden::fillSmooth(src, 5);
    else
        golden::fillNoise(src, 5);
    fillMap(mx, p, 0);
    fillMap(my, p, 1);
    const auto outside = dst.outside();
    const ip::BorderValue value = p.elem == Elem::F16 ? ip::BorderValue{std::numeric_limits<double>::quiet_NaN()} : ip::BorderValue{201, 7, 99, 0};
    golden::Result r;
    switch(p.kernel) {
        case Kernel::Convert:
        case Kernel::ConvertXY: {
            golden::Plane xy(p.dw, p.dh, 2, Elem::F32, 0, 6);
            fillMap(xy, p, 0);
            const auto map = p.kernel == Kernel::Convert ? ip::FixedMap::fromFloat(mx.view(), my.view()) : ip::FixedMap::fromFloat(xy.view());
            for(int y = 0; y < p.dh; ++y) {
                r.add(map.view().xy.row<std::uint8_t>(y), static_cast<std::size_t>(p.dw) * 4);
                r.add(map.view().frac.row<std::uint8_t>(y), static_cast<std::size_t>(p.dw) * 2);
            }
            return r;
        }
        case Kernel::Half: {
            golden::Plane half(p.dw / 2, p.dh / 2, 1, Elem::F32, 0, 7);
            const auto outsideHalf = half.outside();
            ip::halfMap(mx.view(), half.view());
            r.add(half, outsideHalf);
            return r;
        }
        case Kernel::Gather:
            ip::gather(ip::GatherMap::fromFloat(mx.view(), my.view(), src.view().size(), static_cast<int>(src.stride / ip::elemSize(p.elem)), p.cn).view(),
                       src.view(),
                       dst.view(),
                       value);
            break;
        case Kernel::GatherPlanes: {
            golden::Plane depth(p.sw, p.sh, 1, Elem::U16, 0, 10), outDepth(p.dw, p.dh, 1, Elem::U16, 0, 11);
            golden::fillSmooth(depth, 12);
            const auto outsideDepth = outDepth.outside();
            golden::Plane tight(p.sw, p.sh, 1, Elem::U8, 0, 13);
            golden::fillSmooth(tight, 14);
            const auto map = ip::GatherMap::fromFloat(mx.view(), my.view(), {p.sw, p.sh}, p.sw);
            const ip::GatherPlane planes[] = {{tight.view(), dst.view(), {5}}, {depth.view(), outDepth.view(), {65535}}};
            ip::gather(map.view(), planes, 2);
            r.add(outDepth, outsideDepth);
            break;
        }
        case Kernel::Compose: {
            const auto inner = ip::GatherMap::fromFloat(mx.view(), my.view(), {p.dw, p.dh}, p.dw);
            const auto outer = ip::GatherMap::fromFloat(my.view(), mx.view(), src.view().size(), static_cast<int>(src.stride), 1);
            ip::gather(ip::GatherMap::compose(outer.view(), inner.view()).view(), src.view(), dst.view(), value);
            break;
        }
        case Kernel::Linear:
            ip::remapLinear(src.view(), dst.view(), ip::FixedMap::fromFloat(mx.view(), my.view()).view(), p.border, value);
            break;
        case Kernel::Cubic:
            ip::remapCubic(src.view(), dst.view(), ip::FixedMap::fromFloat(mx.view(), my.view()).view(), value);
            break;
    }
    r.add(dst, outside);
    return r;
}

const std::vector<Params> cases = {
    {Kernel::Convert, Elem::U8, 1, 61, 47, 61, 47, true},
    {Kernel::ConvertXY, Elem::U8, 1, 33, 21, 40, 25},
    {Kernel::Gather, Elem::U8, 1, 43, 21, 40, 25, true},
    {Kernel::Gather, Elem::U8, 2, 43, 21, 40, 25},
    {Kernel::Gather, Elem::U8, 3, 1, 1, 3, 2},
    {Kernel::Gather, Elem::U16, 1, 57, 41, 50, 40, true},
    {Kernel::GatherPlanes, Elem::U8, 1, 45, 33, 47, 35},
    {Kernel::Compose, Elem::U8, 1, 57, 41, 50, 40, true},
    {Kernel::Half, Elem::U8, 1, 64, 48, 64, 48, true},
    {Kernel::Linear, Elem::U8, 1, 43, 21, 40, 25, true},
    {Kernel::Linear, Elem::U8, 2, 43, 21, 40, 25},
    {Kernel::Linear, Elem::U8, 3, 1, 1, 3, 2},
    {Kernel::Linear, Elem::U8, 3, 35, 29, 97, 61, false, ip::Border::Reflect},
    {Kernel::Linear, Elem::U16, 1, 57, 41, 50, 40, true},
    {Kernel::Linear, Elem::F32, 1, 57, 41, 50, 40, true},
    {Kernel::Linear, Elem::F16, 1, 57, 41, 50, 40},
    {Kernel::Linear, Elem::F16, 1, 160, 120, 40, 30, true},
    {Kernel::Linear, Elem::U8, 1, 1920, 1080, 1920, 1080},
    {Kernel::Cubic, Elem::U8, 1, 43, 21, 40, 25, true},
    {Kernel::Cubic, Elem::U8, 3, 35, 29, 97, 61},
    {Kernel::Cubic, Elem::F32, 1, 57, 41, 50, 40},
    {Kernel::Cubic, Elem::F16, 1, 57, 41, 50, 40, true},
};

std::vector<golden::Case> goldenCases() {
    std::vector<golden::Case> out;
    for(const auto& p : cases) out.push_back({p.name(), [p] { return run(p); }});
    return out;
}

}  // namespace

TEST_CASE("remap: gather, linear, cubic and the map builders equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][remap]") {
    CHECK_THAT(golden::failures(goldenCases(), DAI_IMGPROC_TEST_DATA_DIR "/remap.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("remap: invalid maps and views throw with the function name", "[imgproc][remap]") {
    golden::Plane src(16, 8, 1, Elem::U8, 0, 1), dst(10, 6, 1, Elem::U8, 0, 2), mx(10, 6, 1, Elem::F32, 0, 3), my(10, 6, 1, Elem::F32, 0, 4);
    for(int y = 0; y < 6; ++y)
        for(int x = 0; x < 10; ++x) {
            reinterpret_cast<float*>(mx.row(y))[x] = static_cast<float>(x) * 1.5f;
            reinterpret_cast<float*>(my.row(y))[x] = static_cast<float>(y);
        }
    const auto map = ip::FixedMap::fromFloat(mx.view(), my.view());
    REQUIRE_NOTHROW(ip::remapLinear(src.view(), dst.view(), map.view()));
    golden::Plane small(9, 6, 1, Elem::U8, 0, 5), three(10, 6, 3, Elem::U8, 0, 6);
    REQUIRE_THROWS_WITH(ip::remapLinear(src.view(), small.view(), map.view()), Catch::Matchers::ContainsSubstring("remapLinear"));
    REQUIRE_THROWS_WITH(ip::remapLinear(src.view(), three.view(), map.view()), Catch::Matchers::ContainsSubstring("remapLinear"));
    REQUIRE_THROWS_WITH(ip::remapCubic(src.view(), golden::Plane(10, 6, 2, Elem::U8, 0, 7).view(), map.view()),
                        Catch::Matchers::ContainsSubstring("remapCubic"));
    const auto gmap = ip::GatherMap::fromFloat(mx.view(), my.view(), {16, 8}, 16);
    golden::Plane padded(16, 8, 1, Elem::U8, 4, 8), tooSmall(16, 3, 1, Elem::U8, 0, 11);
    REQUIRE_THROWS_WITH(ip::gather(gmap.view(), padded.view(), dst.view()), Catch::Matchers::ContainsSubstring("gather"));
    REQUIRE_THROWS_WITH(ip::gather(gmap.view(), tooSmall.view(), dst.view()), Catch::Matchers::ContainsSubstring("gather"));
}
