#include "imgproc/Contour.hpp"

#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using dai::imgproc::Elem;
using dai::imgproc::PointF;
using dai::imgproc::PointI;
using golden::Case;
using golden::Plane;
using golden::Result;
using golden::Rng;

enum class Content : int { Noise, Shapes, Text, Regions, Full, Lines };

const char* contentName(Content c) {
    static const char* names[] = {"noise", "shapes", "text", "regions", "full", "lines"};
    return names[static_cast<int>(c)];
}

std::uint8_t pick(Rng& g, bool labels) {
    return static_cast<std::uint8_t>(labels ? 1 + g.below(3) : 1 + g.below(255));
}

void put(Plane& m, int x, int y, std::uint8_t v) {
    if(x >= 0 && y >= 0 && x < m.width && y < m.height) m.row(y)[x] = v;
}

void fillMask(Plane& m, Content content, int density, bool labels, std::uint64_t seed) {
    Rng g(seed);
    const int w = m.width, h = m.height;
    for(int y = 0; y < h; ++y) std::memset(m.row(y), 0, static_cast<std::size_t>(w));
    switch(content) {
        case Content::Noise:
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x)
                    if(g.below(256) < density) m.row(y)[x] = pick(g, labels);
            break;
        case Content::Text:
            for(int y = g.below(6); y < h; y += 4 + g.below(24)) {
                const int bh = 2 + g.below(18);
                for(int x = g.below(10); x < w; x += 2 + g.below(12)) {
                    const int bw = 2 + g.below(80);
                    for(int yy = y; yy < std::min(h, y + bh); ++yy)
                        for(int xx = x; xx < std::min(w, x + bw); ++xx) m.row(yy)[xx] = 1;
                    x += bw;
                }
                y += bh;
            }
            break;
        case Content::Regions: {
            std::vector<std::array<int, 3>> seeds(static_cast<std::size_t>(2 + g.below(10)));
            for(auto& s : seeds) {
                const int x = g.below(w), y = g.below(h), label = g.below(4);
                s = {x, y, labels ? label : (label & 1) * pick(g, false)};
            }
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x) {
                    std::int64_t best = INT64_MAX;
                    int label = 0;
                    for(const auto& s : seeds) {
                        const std::int64_t d = std::int64_t(x - s[0]) * (x - s[0]) + std::int64_t(y - s[1]) * (y - s[1]) * 2;
                        if(d < best) best = d, label = s[2];
                    }
                    m.row(y)[x] = static_cast<std::uint8_t>(label);
                }
            break;
        }
        case Content::Full:
            for(int y = 0; y < h; ++y)
                for(int x = 0; x < w; ++x) m.row(y)[x] = pick(g, labels);
            break;
        case Content::Lines:
            for(int i = 0; i < 2 + g.below(12); ++i) {
                const bool vertical = g.below(2) != 0;
                const int at = g.below(vertical ? w : h), step = g.below(3);
                const std::uint8_t v = pick(g, labels);
                for(int t = 0; t < (vertical ? h : w); ++t) put(m, vertical ? at + (step * t) / 7 : t, vertical ? t : at + (step * t) / 7, v);
            }
            break;
        default:
            break;
    }
}

template <typename T>
void append(Result& r, const T& v) {
    r.add(&v, sizeof v);
}

template <typename P>
void appendPoints(Result& r, const std::vector<P>& pts) {
    append(r, static_cast<std::int32_t>(pts.size()));
    for(const auto& q : pts) append(r, q.x), append(r, q.y);
}

std::vector<std::vector<PointI>> contours(const ip::ConstImageView& v, ip::ContourMode mode, int value) {
    ip::Contours c;
    ip::findContours(v, mode, c, value);
    std::vector<std::vector<PointI>> out;
    for(std::size_t i = 0; i < c.size(); ++i) out.emplace_back(c.points(i), c.points(i) + c.pointCount(i));
    return out;
}

std::string size(int w, int h) {
    return std::to_string(w) + "x" + std::to_string(h);
}

Case find(int w, int h, Content content, int variant, std::uint64_t seed) {
    const int density = variant == 3 ? 240 : 40 + 60 * variant;
    const bool labels = variant >= 2, list = (variant & 1) != 0, cropped = variant == 1;
    const int value = variant == 2 ? 1 : variant == 3 ? 0 : -1;
    const std::string name = std::string("contour.find/") + (list ? "list" : "external") + "/v" + std::to_string(value) + "/" + size(w, h) + "/"
                             + contentName(content) + std::to_string(density) + (labels ? "/labels" : "/bytes") + (cropped ? "/pad13/crop3-2" : "/pad0/crop0-0")
                             + "/s" + std::to_string(seed);
    return {name, [=] {
                Plane m(w + (cropped ? 3 : 0), h + (cropped ? 2 : 0), 1, Elem::U8, cropped ? 13 : 0, seed * 5 + 1);
                fillMask(m, content, density, labels, seed);
                const auto before = m.buf;
                Result r;
                const auto cs =
                    contours(m.view().roi({cropped ? 3 : 0, cropped ? 2 : 0, w, h}), list ? ip::ContourMode::List : ip::ContourMode::External, value);
                append(r, static_cast<std::int32_t>(cs.size()));
                for(const auto& c : cs) appendPoints(r, c);
                r.outsideChanged = m.buf != before;
                return r;
            }};
}

void appendRect(Result& r, const ip::RotatedRectF& m, bool libm) {
    const auto b = ip::boxPoints(m);
    std::array<float, 13> v{m.center.x, m.center.y, m.width, m.height, m.angle, b[0].x, b[0].y, b[1].x, b[1].y, b[2].x, b[2].y, b[3].x, b[3].y};
    for(float& f : v)
        if(std::isnan(f)) f = std::numeric_limits<float>::quiet_NaN();
    for(std::size_t i = libm ? 4 : 0; i < (libm ? v.size() : 4); ++i) append(r, v[i]);
}

template <typename F>
void guarded(Result& r, F f) {
    try {
        f();
    } catch(const std::exception&) {
        append(r, static_cast<std::uint32_t>(0xEEEEEEEEu));
    }
}

void geomOfInts(Result& r, const std::vector<PointI>& c, bool libm) {
    appendPoints(r, c);
    guarded(r, [&] { appendRect(r, ip::minAreaRect(c.data(), c.size()), libm); });
    if(libm) return;
    guarded(r, [&] { append(r, ip::contourArea(c.data(), c.size())); });
    guarded(r, [&] { append(r, ip::boundingRect(c.data(), c.size())); });
}

float randomFloat(Rng& g, int range) {
    switch(g.below(4)) {
        case 0:
            return static_cast<float>(g.below(2 * range + 1) - range);
        case 1:
            return static_cast<float>(g.below(8 * range + 1) - 4 * range) / 4.0f;
        case 2:
            return g.below(8) == 0
                       ? -0.0f
                       : static_cast<float>(static_cast<std::int64_t>(g.next() >> 40) - (1ll << 23)) / static_cast<float>(1 << 23) * static_cast<float>(range);
        default:
            return static_cast<float>(static_cast<double>(g.next() >> 11) / 9007199254740992.0 * 2.0 - 1.0) * static_cast<float>(range);
    }
}

Case geomMask(int w, int h, Content content, bool libm, std::uint64_t seed) {
    const std::string name = "contour.geom/mask/" + size(w, h) + "/" + contentName(content) + "60/bytes/pad0/crop0-0/s" + std::to_string(seed);
    return {name, [=] {
                Plane m(w, h, 1, Elem::U8, 0, seed * 5 + 1);
                fillMask(m, content, 60, false, seed);
                Result r;
                for(const auto& c : contours(m.view(), ip::ContourMode::List, -1)) geomOfInts(r, c, libm);
                return r;
            }};
}

Case geomInts(int n, int range, bool libm, std::uint64_t seed) {
    return {"contour.geom/ints/n" + std::to_string(n) + "/r" + std::to_string(range) + "/s" + std::to_string(seed), [=] {
                Rng g(seed);
                std::vector<PointI> v;
                for(int skip = 0; skip < 4; ++skip) g.below(skip < 2 ? 7 : 2 * range + 1);
                for(int i = 0; i < n; ++i) {
                    if(!v.empty() && g.below(8) == 0)
                        v.push_back(v[static_cast<std::size_t>(g.below(static_cast<int>(v.size())))]);
                    else
                        v.push_back({g.below(2 * range + 1) - range, g.below(2 * range + 1) - range});
                }
                Result r;
                geomOfInts(r, v, libm);
                return r;
            }};
}

Case geomFloats(int n, int range, std::uint64_t seed) {
    return {"contour.geom/floats/n" + std::to_string(n) + "/r" + std::to_string(range) + "/s" + std::to_string(seed), [=] {
                Rng g(seed);
                std::vector<PointF> v;
                for(int i = 0; i < n; ++i) {
                    if(!v.empty() && g.below(8) == 0)
                        v.push_back(v[static_cast<std::size_t>(g.below(static_cast<int>(v.size())))]);
                    else
                        v.push_back({randomFloat(g, range), randomFloat(g, range)});
                }
                Result r;
                appendPoints(r, v);
                guarded(r, [&] { append(r, ip::boundingRect(v.data(), v.size())); });
                return r;
            }};
}

Case fill(int w, int h, int shape, int n, std::uint64_t seed) {
    const std::string name =
        "contour.fill/" + size(w, h) + "/pad0/shape" + std::to_string(shape) + "/n" + std::to_string(n) + "/mode0/v1/s" + std::to_string(seed);
    return {name, [=] {
                Rng g(seed);
                std::vector<PointI> v;
                if(shape == 0) {
                    const int cx = g.below(w + 20) - 10, cy = g.below(h + 20) - 10, ux = g.below(17) - 8, uy = g.below(9), s = g.below(40), t = g.below(12);
                    const int sx[4] = {-1, 1, 1, -1}, sy[4] = {-1, -1, 1, 1}, dx[4] = {2, -2, -2, 2}, dy[4] = {2, 2, -2, -2};
                    for(int k = 0; k < 4; ++k)
                        v.push_back({cx + (sx[k] * s * ux - sy[k] * t * uy) / 4 + dx[k], cy + (sx[k] * s * uy + sy[k] * t * ux) / 4 + dy[k]});
                } else {
                    for(int k = 0; k < n; ++k) {
                        if(shape == 1) {
                            const int x = g.below(2 * w + 1) - w / 2;
                            v.push_back({x, g.below(2 * h + 1) - h / 2});
                        } else if(!v.empty() && g.below(3) == 0) {
                            v.push_back(v.back());
                        } else {
                            const int x = g.below(4) + w / 2 - 1;
                            v.push_back({x, g.below(4) + h / 2 - 1});
                        }
                    }
                }
                Plane img(w, h, 1, Elem::U8, 0, seed * 7 + 3);
                golden::fillNoise(img, seed + 1);
                const auto before = img.outside();
                ip::fillPoly(img.view(), v.data(), v.size(), 1);
                Result r;
                r.add(img, before);
                return r;
            }};
}

std::string hexText(const std::string& text) {
    std::string hex;
    for(unsigned char c : text) hex += "0123456789abcdef"[c >> 4], hex += "0123456789abcdef"[c & 15];
    return hex;
}

Case text(int w, int h, int ch, Elem e, const std::string& s, int y, std::array<double, 3> color, std::uint64_t seed) {
    std::string col;
    for(double c : color) {
        char b[32];
        std::snprintf(b, sizeof b, "%.17g", c);
        col += (col.empty() ? "" : "-") + std::string(b);
    }
    const char* type = e == Elem::U16 ? "/u16" : e == Elem::F16 ? "/f16" : e == Elem::S32 ? "/s32" : "";
    const std::string name = "contour.text/" + size(w, h) + "x" + std::to_string(ch) + type + "/pad0/at10," + std::to_string(y) + "/scale1/t2/c" + col + "/"
                             + hexText(s) + "/s" + std::to_string(seed);
    return {name, [=] {
                Plane img(w, h, ch, e, 0, seed * 11 + 5);
                golden::fillNoise(img, seed);
                const auto before = img.outside();
                ip::putText(img.view(), s, {10, y}, {color[0], color[1], color[2], 0.0});
                Result r;
                r.add(img, before);
                return r;
            }};
}

std::vector<Case> cases() {
    const std::array<double, 3> green{0, 255, 0}, saturating{-5, 70000, 1234.5};
    return {
        find(1, 1, Content::Noise, 0, 1),
        find(1, 1, Content::Full, 3, 20),
        find(17, 5, Content::Text, 1, 130),
        find(17, 5, Content::Regions, 2, 135),
        find(17, 5, Content::Lines, 3, 144),
        find(64, 48, Content::Noise, 1, 146),
        find(64, 48, Content::Regions, 3, 160),
        find(64, 48, Content::Full, 2, 163),
        find(640, 480, Content::Text, 0, 173),
        find(640, 480, Content::Regions, 3, 176),
        find(1920, 1080, Content::Noise, 0, 181),
        find(1920, 1080, Content::Text, 3, 186),
        geomMask(64, 48, Content::Noise, false, 2),
        geomMask(640, 480, Content::Text, false, 9),
        geomMask(17, 5, Content::Regions, false, 10),
        geomMask(64, 48, Content::Lines, false, 17),
        geomInts(1, 1, false, 19),
        geomInts(2, 1, false, 23),
        geomInts(3, 100, false, 29),
        geomInts(4, 3, false, 32),
        geomInts(33, 1048576, false, 46),
        geomInts(500, 100, false, 49),
        geomFloats(1, 1, 51),
        geomFloats(4, 100, 65),
        geomFloats(500, 1048576, 82),
        fill(1, 1, 0, 4, 1),
        fill(5, 3, 1, 3, 28),
        fill(5, 3, 1, 16, 37),
        fill(5, 3, 2, 5, 46),
        fill(64, 48, 0, 4, 49),
        fill(64, 48, 1, 16, 61),
        fill(640, 480, 0, 4, 73),
        fill(640, 480, 1, 16, 85),
        fill(640, 480, 2, 1, 88),
        text(640, 400, 3, Elem::U8, "FPS: 29.97", 30, green, 1),
        text(300, 60, 1, Elem::U8, "FPS: 29.97", 30, green, 9),
        text(120, 40, 3, Elem::U8, "Latency: 33ms", 60, green, 14),
        text(640, 400, 1, Elem::U16, "FPS: 29.97", 30, green, 50),
        text(640, 400, 3, Elem::U16, "Latency: 1234ms", 60, green, 57),
        text(640, 400, 1, Elem::F16, "FPS: 29.97", 30, green, 58),
        text(640, 400, 3, Elem::F16, "Latency: 1234ms", 60, green, 65),
        text(640, 400, 1, Elem::S32, "FPS: 29.97", 30, green, 66),
        text(640, 400, 1, Elem::U16, "Latency: 33ms", 30, saturating, 76),
        text(640, 400, 3, Elem::F16, "Latency: 33ms", 30, saturating, 85),
        text(640, 400, 1, Elem::S32, "Latency: 33ms", 30, saturating, 88),
    };
}

std::vector<Case> libmCases() {
    return {
        geomMask(64, 48, Content::Noise, true, 2),
        geomMask(640, 480, Content::Text, true, 9),
        geomInts(2, 1, true, 23),
        geomInts(3, 100, true, 29),
        geomInts(500, 100, true, 49),
    };
}

}  // namespace

TEST_CASE("contour: kernels equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][contour]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/contour.tsv"), Catch::Matchers::IsEmpty());
}

#ifdef GOLDEN_GLIBC_MATH
TEST_CASE("contour: the minAreaRect angle and boxPoints with atan2, sin, cos of glibc x86-64 equal the recorded hashes", "[imgproc][contour]") {
    CHECK_THAT(golden::failures(libmCases(), DAI_IMGPROC_TEST_DATA_DIR "/contour_libm.tsv"), Catch::Matchers::IsEmpty());
}
#endif

TEST_CASE("contour: invalid input throws with the function name", "[imgproc][contour]") {
    Plane mask(8, 4, 1, Elem::U8, 0, 1), wide(8, 4, 1, Elem::U16, 0, 2);
    ip::Contours c;
    REQUIRE_THROWS_WITH(ip::findContours(wide.view(), ip::ContourMode::External, c), Catch::Matchers::ContainsSubstring("findContours"));
    REQUIRE_THROWS_WITH(ip::findContours(mask.view(), ip::ContourMode::External, c, 256), Catch::Matchers::ContainsSubstring("findContours"));
    REQUIRE(c.empty());
    const std::vector<PointI> far{{0, 0}, {1 << 30, 0}};
    REQUIRE_THROWS_WITH(ip::boundingRect(far.data(), far.size()), Catch::Matchers::ContainsSubstring("boundingRect"));
    REQUIRE(ip::contourArea(nullptr, 0) == 0.0);
}
