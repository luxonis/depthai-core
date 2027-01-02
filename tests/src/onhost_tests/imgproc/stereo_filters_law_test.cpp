#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/BrightnessFilter/BrightnessFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/DecimationFilter/DecimationFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/MedianFilter/MedianFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/SpatialFilter/SpatialFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/SpeckleFilter/SpeckleFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/TemporalFilter/TemporalFilter.cpp"
#include "../../../../device/rvc4/src/pipeline/node/StereoDepth/ThresholdFilter/ThresholdFilter.cpp"
#include "golden.hpp"

namespace {

using Pixels = std::vector<std::uint16_t>;
using Frame = std::shared_ptr<dai::ImgFrame>;

constexpr int W = 48, H = 32;

std::size_t at(int x, int y, int w = W) {
    return static_cast<std::size_t>(y) * w + x;
}

Frame frameOf(const Pixels& v, int w, int h) {
    auto f = std::make_shared<dai::ImgFrame>();
    std::vector<std::uint8_t> data(v.size() * 2);
    std::memcpy(data.data(), v.data(), data.size());
    f->setData(std::move(data));
    f->setWidth(w);
    f->setHeight(h);
    f->setType(dai::ImgFrame::Type::RAW16);
    f->setStride(w * 2);
    return f;
}

Pixels pixelsOf(const dai::ImgFrame& f) {
    Pixels v(static_cast<std::size_t>(f.getWidth()) * f.getHeight());
    std::memcpy(v.data(), f.data->getData().data(), v.size() * 2);
    return v;
}

Pixels noise(std::uint64_t seed, int lo, int hi, int zeroOneIn = 0, int w = W, int h = H) {
    golden::Rng r(seed);
    Pixels v(static_cast<std::size_t>(w) * h);
    for(auto& p : v) p = static_cast<std::uint16_t>(zeroOneIn > 0 && r.below(zeroOneIn) == 0 ? 0 : lo + r.below(hi - lo + 1));
    return v;
}

Pixels spatial(const Pixels& in, float alpha, int delta, int iterations, int radius) {
    auto f = frameOf(in, W, H);
    dai::SpatialFilter s;
    s.Init(alpha, delta, iterations, radius);
    s.process(f);
    return pixelsOf(*f);
}

struct Temporal {
    dai::TemporalFilter<std::uint16_t> filter;
    Temporal(float alpha, int delta, int mode) {
        filter.Init(static_cast<std::size_t>(W) * H * 2, alpha, delta, mode);
    }
    Pixels operator()(Pixels frame) {
        filter.process(reinterpret_cast<std::uint8_t*>(frame.data()), H, W);
        return frame;
    }
};

Pixels decimate(const Pixels& in, int factor, DecimationMode mode) {
    auto src = frameOf(in, W, H);
    auto dst = frameOf(Pixels(static_cast<std::size_t>(W / factor) * (H / factor), 0x7777), W / factor, H / factor);
    dai::DecimationFilter d;
    d.Init(factor, mode);
    d.process(src, dst);
    return pixelsOf(*dst);
}

Pixels median(const Pixels& in, int size) {
    auto src = frameOf(in, W, H);
    auto dst = frameOf(Pixels(in.size(), 0x7777), W, H);
    dai2::MedianFilter().process(*src, *dst, size);
    return pixelsOf(*dst);
}

}  // namespace

TEST_CASE("stereo filter laws: spatial with alpha 1 or no iteration leaves a frame unchanged", "[imgproc][stereo_filters]") {
    const auto in = noise(1, 2, 3000, 7);
    CHECK(spatial(in, 1.0f, 200, 3, 0) == in);
    CHECK(spatial(in, 0.5f, 200, 0, 4) == in);
}

TEST_CASE("stereo filter laws: spatial keeps a flat frame", "[imgproc][stereo_filters]") {
    const Pixels in(static_cast<std::size_t>(W) * H, 1234);
    for(const float alpha : {0.1f, 0.5f, 0.9f})
        for(const int iterations : {1, 3}) CHECK(spatial(in, alpha, 50, iterations, 3) == in);
}

TEST_CASE("stereo filter laws: spatial keeps an edge larger than delta", "[imgproc][stereo_filters]") {
    Pixels columns(static_cast<std::size_t>(W) * H), rows(columns.size());
    for(int y = 0; y < H; ++y)
        for(int x = 0; x < W; ++x) {
            columns[at(x, y)] = x < W / 2 ? 500 : 900;
            rows[at(x, y)] = y < H / 2 ? 500 : 900;
        }
    CHECK(spatial(columns, 0.5f, 399, 2, 0) == columns);
    CHECK(spatial(rows, 0.5f, 399, 2, 0) == rows);
}

TEST_CASE("stereo filter laws: spatial output of a frame without holes stays in its value range", "[imgproc][stereo_filters]") {
    const auto in = noise(2, 700, 1300);
    const auto out = spatial(in, 0.4f, 255, 2, 0);
    CHECK(*std::min_element(out.begin(), out.end()) >= *std::min_element(in.begin(), in.end()));
    CHECK(*std::max_element(out.begin(), out.end()) <= *std::max_element(in.begin(), in.end()));
    CHECK(out != in);
}

TEST_CASE("stereo filter laws: temporal passes the first frame after Init unchanged", "[imgproc][stereo_filters]") {
    const auto in = noise(3, 1, 5000, 5);
    for(int mode = 0; mode <= 8; ++mode) {
        INFO("mode " << mode);
        Temporal t(0.4f, 100, mode);
        CHECK(t(in) == in);
    }
}

TEST_CASE("stereo filter laws: temporal keeps a constant sequence with alpha 0.5", "[imgproc][stereo_filters]") {
    const auto in = noise(4, 1, 5000);
    Temporal t(0.5f, 100, 3);
    for(int k = 0; k < 10; ++k) REQUIRE(t(in) == in);
}

TEST_CASE("stereo filter laws: temporal blends only the frames that differ by less than delta", "[imgproc][stereo_filters]") {
    const Pixels first(static_cast<std::size_t>(W) * H, 1000);
    Temporal near(0.5f, 201, 0), far(0.5f, 200, 0);
    near(first);
    far(first);
    const Pixels second(first.size(), 1200);
    CHECK(near(second) == Pixels(first.size(), 1100));
    CHECK(far(second) == second);
}

TEST_CASE("stereo filter laws: temporal fills a hole from history only as its persistency mode allows", "[imgproc][stereo_filters]") {
    const Pixels valid(static_cast<std::size_t>(W) * H, 1000), holes(valid.size(), 0);
    Temporal off(0.5f, 100, 0), forever(0.5f, 100, 8);
    off(valid);
    forever(valid);
    CHECK(off(holes) == holes);
    CHECK(forever(holes) == valid);
}

TEST_CASE("stereo filter laws: temporal started again with other settings forgets the earlier frames", "[imgproc][stereo_filters]") {
    Temporal t(0.4f, 100, 8);
    for(int k = 0; k < 4; ++k) t(noise(5 + k, 1000, 1050));
    t.filter.Init(static_cast<std::size_t>(W) * H * 2, 0.5f, 100, 8);
    const auto in = noise(9, 1000, 1050, 4);
    CHECK(t(in) == in);
}

TEST_CASE("stereo filter laws: decimation of a flat block gives its value in each mode", "[imgproc][stereo_filters]") {
    Pixels in(static_cast<std::size_t>(W) * H);
    for(int y = 0; y < H; ++y)
        for(int x = 0; x < W; ++x) in[at(x, y)] = static_cast<std::uint16_t>(100 + (x / 4) * 10 + (y / 4) * 1000);
    for(const auto mode : {PIXEL_SKIPPING, NON_ZERO_MEDIAN, NON_ZERO_MEAN}) {
        INFO("mode " << mode);
        const auto out = decimate(in, 4, mode);
        for(int y = 0; y < H / 4; ++y)
            for(int x = 0; x < W / 4; ++x) REQUIRE(out[at(x, y, W / 4)] == 100 + x * 10 + y * 1000);
    }
}

TEST_CASE("stereo filter laws: decimation by median or mean skips invalid pixels", "[imgproc][stereo_filters]") {
    Pixels in(static_cast<std::size_t>(W) * H, 0);
    for(int y = 0; y < H; ++y)
        for(int x = 0; x < W; ++x)
            if((x / 2 + y / 2) % 2 == 0 && (x + y) % 3 != 0) in[at(x, y)] = 700;
    for(const auto mode : {NON_ZERO_MEDIAN, NON_ZERO_MEAN}) {
        INFO("mode " << mode);
        const auto out = decimate(in, 2, mode);
        for(int y = 0; y < H / 2; ++y)
            for(int x = 0; x < W / 2; ++x) REQUIRE(out[at(x, y, W / 2)] == ((x + y) % 2 == 0 ? 700 : 0));
    }
}

TEST_CASE("stereo filter laws: brightness masks exactly the pixels with a reference outside the range", "[imgproc][stereo_filters]") {
    const auto disparity = noise(10, 1, 3000);
    golden::Rng r(11);
    std::vector<std::uint8_t> reference(disparity.size());
    for(auto& b : reference) b = static_cast<std::uint8_t>(r.next());
    auto ref = std::make_shared<dai::ImgFrame>();
    ref->setData(reference);
    ref->setWidth(W);
    ref->setHeight(H);
    ref->setType(dai::ImgFrame::Type::RAW8);
    auto disp = frameOf(disparity, W, H);
    dai::BrightnessFilter().process(ref, disp, 40, 200);
    const auto out = pixelsOf(*disp);
    for(std::size_t i = 0; i < out.size(); ++i) REQUIRE(out[i] == (reference[i] < 40 || reference[i] > 200 ? 0 : disparity[i]));
}

TEST_CASE("stereo filter laws: threshold keeps the range, clears the rest and is idempotent", "[imgproc][stereo_filters]") {
    const auto in = noise(12, 0, 20000);
    auto f = frameOf(in, W, H);
    dai::ThresholdFilter().process(f, 400, 9000);
    const auto once = pixelsOf(*f);
    for(std::size_t i = 0; i < in.size(); ++i) REQUIRE(once[i] == (in[i] < 400 || in[i] > 9000 ? 0 : in[i]));
    dai::ThresholdFilter().process(f, 400, 9000);
    CHECK(pixelsOf(*f) == once);
}

TEST_CASE("stereo filter laws: median keeps a flat frame and removes a single outlier", "[imgproc][stereo_filters]") {
    Pixels flat(static_cast<std::size_t>(W) * H, 900);
    for(const int size : {3, 5}) CHECK(median(flat, size) == flat);
    auto outlier = flat;
    outlier[at(W / 2, H / 2)] = 40000;
    outlier[at(5, 7)] = 0;
    for(const int size : {3, 5}) CHECK(median(outlier, size) == flat);
}

TEST_CASE("stereo filter laws: median output stays in the value range of its window", "[imgproc][stereo_filters]") {
    const auto in = noise(13, 1, 60000, 6);
    const auto out = median(in, 3);
    for(int y = 1; y + 1 < H; ++y)
        for(int x = 1; x + 1 < W; ++x) {
            std::uint16_t lo = 65535, hi = 0;
            for(int dy = -1; dy <= 1; ++dy)
                for(int dx = -1; dx <= 1; ++dx) {
                    lo = std::min(lo, in[at(x + dx, y + dy)]);
                    hi = std::max(hi, in[at(x + dx, y + dy)]);
                }
            REQUIRE(out[at(x, y)] >= lo);
            REQUIRE(out[at(x, y)] <= hi);
        }
}

TEST_CASE("stereo filter laws: speckle clears a small island and keeps a large region", "[imgproc][stereo_filters]") {
    Pixels in(static_cast<std::size_t>(W) * H, 2000);
    for(int y = 10; y < 13; ++y)
        for(int x = 20; x < 23; ++x) in[at(x, y)] = 6000;
    auto f = frameOf(in, W, H);
    dai::SpeckleFilter().process(f, 50, 100);
    auto expected = in;
    for(int y = 10; y < 13; ++y)
        for(int x = 20; x < 23; ++x) expected[at(x, y)] = 0;
    CHECK(pixelsOf(*f) == expected);
}

TEST_CASE("stereo filter laws: depth is focal times baseline over disparity in each unit", "[imgproc][depth]") {
    std::vector<std::uint16_t> table(dai::imgproc::depthTableSize);
    const float focal = 450.0f, baseline = 0.075f;
    for(const int scale : {1, 4, 8})
        for(const auto unit : {dai::LengthUnit::METER, dai::LengthUnit::CENTIMETER, dai::LengthUnit::MILLIMETER, dai::LengthUnit::INCH}) {
            const float numerator = baseline * dai::getLengthUnitMultiplier(unit) * focal;
            dai::imgproc::disparityTable(numerator, scale, table.data());
            INFO("scale " << scale << ", numerator " << numerator);
            REQUIRE(table[0] == 0);
            const double first = numerator * 16.0 * scale / 65535.0;
            for(std::size_t d = static_cast<std::size_t>(std::ceil(first)) + 1; d < table.size(); ++d) {
                const double z = numerator * 16.0 * scale / static_cast<double>(d);
                REQUIRE(std::abs(table[d] - z) <= 1.0);
                REQUIRE(table[d] <= table[d - 1]);
            }
        }
}
