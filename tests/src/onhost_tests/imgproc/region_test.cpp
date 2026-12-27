#include "imgproc/Region.hpp"

#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstring>
#include <memory>

#include "golden.hpp"

namespace {

using dai::imgproc::Elem;
using golden::Case;
using golden::Plane;
using golden::Result;
using golden::Rng;

enum class Content : int { Disparity = 0, Noise = 1, Levels = 2, Blobs = 3, Full = 4 };

const char* contentName(Content c) {
    return c == Content::Disparity ? "disp" : c == Content::Noise ? "noise" : c == Content::Levels ? "levels" : c == Content::Blobs ? "blobs" : "full";
}

void put(Plane& p, int x, int y, int v) {
    if(p.elem == Elem::U8)
        p.row(y)[x] = static_cast<std::uint8_t>(v);
    else
        std::memcpy(p.row(y) + 2 * x, &v, 2);
}

void fillContent(Plane& p, Content c, int range, int holes, int speckles, std::uint64_t seed) {
    if(c == Content::Noise) {
        golden::fillNoise(p, seed);
        return;
    }
    Rng g(seed);
    if(c == Content::Full) {
        for(int y = 0; y < p.height; ++y)
            for(int x = 0; x < p.width; ++x) put(p, x, y, range - 1);
        return;
    }
    if(c == Content::Blobs) {
        std::vector<std::uint8_t> m(static_cast<std::size_t>(p.width) * p.height, 0);
        const int shapes = 1 + p.width * p.height / 2000;
        for(int k = 0; k < shapes; ++k) {
            const int cx = g.below(p.width), cy = g.below(p.height), rx = 1 + g.below(30), ry = 1 + g.below(30);
            const bool disk = g.below(2) != 0;
            for(int y = std::max(0, cy - ry); y < std::min(p.height, cy + ry); ++y)
                for(int x = std::max(0, cx - rx); x < std::min(p.width, cx + rx); ++x)
                    if(!disk || (x - cx) * (x - cx) * ry * ry + (y - cy) * (y - cy) * rx * rx <= rx * rx * ry * ry)
                        m[static_cast<std::size_t>(y) * p.width + x] = 1;
        }
        for(int y = 0; y < p.height; ++y)
            for(int x = 0; x < p.width; ++x) {
                const bool border = x == 0 || y == 0 || x == p.width - 1 || y == p.height - 1;
                const bool dot = g.below(1000) < speckles;
                put(p, x, y, border ? 0 : (m[static_cast<std::size_t>(y) * p.width + x] != 0) != dot ? 1 : 0);
            }
        return;
    }
    const int cell = 4 + g.below(40);
    const int cellsX = p.width / cell + 2;
    std::vector<int> base(static_cast<std::size_t>(cellsX) * (p.height / cell + 2)), slope(base.size());
    for(std::size_t i = 0; i < base.size(); ++i) {
        base[i] = g.below(range);
        slope[i] = g.below(9) - 4;
    }
    const int noise = c == Content::Levels ? 0 : 1 + g.below(4);
    for(int y = 0; y < p.height; ++y)
        for(int x = 0; x < p.width; ++x) {
            const std::size_t k = static_cast<std::size_t>(y / cell) * cellsX + x / cell;
            int v = c == Content::Levels ? base[k] % 4 * std::max(1, range / 4) : base[k] + slope[k] * (x % cell + y % cell) + g.below(2 * noise + 1) - noise;
            if(g.below(1000) < speckles) v = g.below(range);
            if(g.below(1000) < holes) v = 0;
            put(p, x, y, std::min(range - 1, std::max(0, v)));
        }
}

struct Input {
    Plane plane;
    dai::imgproc::ImageView view;
};

std::shared_ptr<Input> input(int w, int h, Elem e, bool crop, int pad, std::uint64_t guard, Content c, int range, int holes, int speckles, std::uint64_t seed) {
    auto in = std::make_shared<Input>();
    const int cx = crop ? (pad == 8 ? 5 : pad == 6 ? 3 : pad == 5 ? 2 : 1) : 0, cy = crop ? (pad == 8 ? 1 : pad == 5 ? 3 : 2) : 0;
    in->plane = Plane(w + cx, h + cy, 1, e, crop ? pad : 0, guard);
    fillContent(in->plane, c, range, holes, speckles, seed);
    in->view = in->plane.view().roi({cx, cy, w, h});
    return in;
}

std::string crop(bool on, int pad) {
    return on ? "/pad" + std::to_string(pad) + "/crop" + (pad == 8 ? "5-1" : pad == 6 ? "3-2" : "1-2") : "/pad0/crop0-0";
}

std::string size(int w, int h) {
    return std::to_string(w) + "x" + std::to_string(h);
}

Case speckle(bool s16, int w, int h, int maxSize, int maxDiff, Content c, int range, std::uint64_t seed) {
    const bool cropped = seed % 2 == 0;
    const std::string name = std::string("region.speckle/") + (s16 ? "s16/" : "u8/") + size(w, h) + "/size" + std::to_string(maxSize) + "-diff"
                             + std::to_string(maxDiff) + "/" + contentName(c) + std::to_string(range) + "-30-20" + crop(cropped, 6) + "/s"
                             + std::to_string(seed);
    return {name, [=] {
                const auto in = input(w, h, s16 ? Elem::S16 : Elem::U8, cropped, 6, seed * 5 + 1, c, range, 30, 20, seed);
                const auto before = in->plane.outside();
                dai::imgproc::WorkMemory work;
                dai::imgproc::filterSpeckles(in->view, maxSize, maxDiff, work);
                Result r;
                r.add(in->plane, before);
                return r;
            }};
}

Case flood(int w, int h, int x, int y, int value, Content c, int range, std::uint64_t seed) {
    const bool cropped = seed % 2 == 0;
    const std::string name = "region.flood4/u8/" + size(w, h) + "/at" + std::to_string(x) + "-" + std::to_string(y) + "-new" + std::to_string(value) + "/"
                             + contentName(c) + std::to_string(range) + crop(cropped, 8) + "/s" + std::to_string(seed);
    return {name, [=] {
                const auto in = input(w, h, Elem::U8, cropped, 8, seed * 5 + 2, c, range, 0, c == Content::Blobs ? 3 : 0, seed);
                const auto before = in->plane.outside();
                dai::imgproc::floodFill4(in->view, {x, y}, static_cast<std::uint8_t>(value));
                Result r;
                r.add(in->plane, before);
                return r;
            }};
}

Case distance(bool l2, int w, int h, Content c, std::uint64_t seed) {
    const bool cropped = seed % 2 == 0;
    const std::string name = std::string("region.distance/") + (l2 ? "l2precise/" : "l1/") + size(w, h) + "/" + contentName(c)
                             + (cropped ? "/pad5-12/crop2-3" : "/pad0-0/crop0-0") + "/s" + std::to_string(seed);
    return {name, [=] {
                const auto in = input(w, h, Elem::U8, cropped, 5, seed * 5 + 3, c, 256, 0, 4, seed);
                if(c == Content::Blobs)
                    for(int y = 0; y < in->plane.height; ++y)
                        for(int x = 0; x < in->plane.width; ++x) in->plane.row(y)[x] = in->plane.row(y)[x] != 0 ? 0 : 255;
                Plane out(w, h, 1, Elem::F32, cropped ? 12 : 0, seed * 5 + 4);
                const auto before = out.outside();
                if(l2)
                    dai::imgproc::distanceL2Precise(in->view, out.view());
                else
                    dai::imgproc::distanceL1(in->view, out.view());
                Result r;
                r.add(out, before);
                return r;
            }};
}

Case mask(int kernel, int w, int h, Content c, int range, std::uint64_t seed) {
    static const char* kernels[] = {"components8", "bounding"};
    const bool cropped = seed % 2 == 0;
    const std::string name = std::string("region.") + kernels[kernel] + "/" + size(w, h) + "/" + contentName(c) + std::to_string(range) + crop(cropped, 3)
                             + "/s" + std::to_string(seed);
    return {name, [=] {
                const auto in = input(w, h, Elem::U8, cropped, 3, seed * 5 + 5, c, range, c == Content::Disparity ? 300 : 0, 4, seed);
                Result r;
                if(kernel == 0) {
                    Plane labels(w, h, 1, Elem::S32, cropped ? 12 : 0, seed * 5 + 6);
                    const auto before = labels.outside();
                    std::vector<dai::imgproc::ComponentStats> stats;
                    const int count = dai::imgproc::connectedComponents8(in->view, labels.view(), stats);
                    r.add(labels, before);
                    r.add(&count, sizeof count);
                    r.add(stats.data(), stats.size() * sizeof(stats[0]));
                } else {
                    const auto rect = dai::imgproc::boundingRect(in->view);
                    r.add(&rect, sizeof rect);
                }
                return r;
            }};
}

std::vector<Case> cases() {
    const auto disp = Content::Disparity, noise = Content::Noise, levels = Content::Levels, blobs = Content::Blobs, full = Content::Full;
    return {
        speckle(false, 1, 1, 50, 2, disp, 256, 1),
        speckle(true, 1, 1, 20, -8, disp, 65536, 12),
        speckle(false, 3, 2, 0, 2, disp, 256, 15),
        speckle(true, 3, 2, 1, 0, disp, 8192, 22),
        speckle(false, 17, 9, 200, 16, disp, 256, 26),
        speckle(false, 17, 9, 20, -1, disp, 256, 30),
        speckle(true, 17, 9, 100000000, 32, disp, 8192, 35),
        speckle(false, 64, 48, 200, 16, levels, 256, 38),
        speckle(true, 64, 48, 0, 16, disp, 65536, 45),
        speckle(false, 640, 400, 200, 16, noise, 256, 54),
        speckle(false, 1280, 800, 50, 2, disp, 256, 57),
        speckle(true, 1280, 800, 50, 16, noise, 8192, 59),
        speckle(true, 1280, 800, 200, 128, disp, 65536, 60),
        flood(1, 1, 0, 0, 2, blobs, 2, 1001),
        flood(2, 3, 0, 0, 2, blobs, 2, 1006),
        flood(19, 7, 0, 0, 2, noise, 2, 1013),
        flood(1282, 802, 0, 0, 2, blobs, 2, 1023),
        distance(false, 1, 1, blobs, 2001),
        distance(true, 1, 1, blobs, 2005),
        distance(false, 1, 7, noise, 2010),
        distance(true, 1, 7, full, 2015),
        distance(false, 9, 1, full, 2019),
        distance(true, 9, 1, noise, 2022),
        distance(false, 23, 17, blobs, 2025),
        distance(false, 23, 17, full, 2027),
        distance(true, 23, 17, noise, 2030),
        distance(true, 23, 17, levels, 2032),
        distance(false, 641, 479, blobs, 2041),
        distance(true, 641, 479, blobs, 2042),
        mask(0, 1, 1, blobs, 2, 3001),
        mask(0, 2, 5, levels, 2, 3006),
        mask(0, 7, 1, noise, 256, 3011),
        mask(0, 29, 13, disp, 256, 3016),
        mask(0, 200, 120, noise, 256, 3019),
        mask(0, 200, 120, disp, 256, 3020),
        mask(0, 1281, 721, blobs, 2, 3021),
        mask(1, 1, 1, levels, 2, 3022),
        mask(1, 2, 5, noise, 256, 3025),
        mask(1, 7, 1, levels, 2, 3026),
        mask(1, 29, 13, noise, 256, 3029),
        mask(1, 1281, 721, levels, 2, 3032),
    };
}

}  // namespace

TEST_CASE("region: kernels equal the recorded OpenCV 4.11 hashes at each SIMD level", "[imgproc][region]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/region.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("region: speckle work memory kept between frames of different sizes", "[imgproc][region]") {
    dai::imgproc::WorkMemory kept;
    std::uint64_t seed = 7;
    for(const auto& [w, h] : {std::pair<int, int>{64, 48}, {640, 400}, {17, 9}, {333, 111}}) {
        Plane a(w, h, 1, Elem::S16, 0, 1), b(w, h, 1, Elem::S16, 0, 1);
        golden::fillNoise(a, seed);
        golden::fillNoise(b, seed++);
        dai::imgproc::filterSpeckles(a.view(), 50, 300, kept);
        dai::imgproc::WorkMemory once;
        dai::imgproc::filterSpeckles(b.view(), 50, 300, once);
        REQUIRE(a.buf == b.buf);
    }
}

TEST_CASE("region: connectedComponents8 grows a small stats table", "[imgproc][region]") {
    Plane dots(64, 64, 1, Elem::U8, 0, 3), labels(64, 64, 1, Elem::S32, 0, 4);
    for(int y = 0; y < 64; ++y)
        for(int x = 0; x < 64; ++x) dots.row(y)[x] = (x % 2 == 0 && y % 2 == 0) ? 255 : 0;
    std::vector<dai::imgproc::ComponentStats> stats;
    REQUIRE(dai::imgproc::connectedComponents8(dots.view(), labels.view(), stats) == 1025);
    REQUIRE(stats.size() == 1025);
    REQUIRE(stats[1].area == 1);
    REQUIRE(stats[0].area == 64 * 64 - 1024);
    REQUIRE(reinterpret_cast<const std::int32_t*>(labels.row(62))[62] == 1024);
}

TEST_CASE("region: invalid speckle input throws with the function name", "[imgproc][region]") {
    dai::imgproc::WorkMemory work;
    Plane f32(8, 4, 1, Elem::F32, 0, 1), wide(32768, 1, 1, Elem::U8, 0, 2);
    REQUIRE_THROWS_WITH(dai::imgproc::filterSpeckles(f32.view(), 10, 1, work), Catch::Matchers::ContainsSubstring("filterSpeckles"));
    REQUIRE_THROWS_WITH(dai::imgproc::filterSpeckles(wide.view(), 10, 1, work), Catch::Matchers::ContainsSubstring("filterSpeckles"));
}
