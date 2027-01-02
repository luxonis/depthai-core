#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <type_traits>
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

using Frame = std::shared_ptr<dai::ImgFrame>;

std::vector<std::uint16_t> disparity(int w, int h, std::uint64_t seed, int maxValue) {
    golden::Rng r(seed);
    std::vector<std::uint16_t> v(static_cast<std::size_t>(w) * h);
    const int base = maxValue / 4 + r.below(maxValue / 4);
    const int gx = r.below(9) - 4, gy = r.below(9) - 4;
    for(int y = 0; y < h; ++y)
        for(int x = 0; x < w; ++x)
            v[static_cast<std::size_t>(y) * w + x] = static_cast<std::uint16_t>(std::clamp(base + (gx * x + gy * y) / 2 + r.below(41) - 20, 1, maxValue));
    for(int k = 0; k < 6; ++k) {
        const int rw = 4 + r.below(w / 3), rh = 4 + r.below(h / 3), rx = r.below(w - rw), ry = r.below(h - rh), d = 1 + r.below(maxValue);
        for(int y = ry; y < ry + rh; ++y)
            for(int x = rx; x < rx + rw; ++x) v[static_cast<std::size_t>(y) * w + x] = static_cast<std::uint16_t>(std::clamp(d + r.below(17) - 8, 1, maxValue));
    }
    for(int k = 0; k < w * h / 40; ++k) {
        const int x = r.below(w), y = r.below(h), s = 1 + r.below(4);
        const auto d = static_cast<std::uint16_t>(r.below(3) == 0 ? 0 : 1 + r.below(maxValue));
        for(int yy = y; yy < std::min(h, y + s); ++yy)
            for(int xx = x; xx < std::min(w, x + s); ++xx) v[static_cast<std::size_t>(yy) * w + xx] = d;
    }
    return v;
}

Frame frame(int w, int h, dai::ImgFrame::Type type, int bpp, const void* pixels, std::size_t pixelBytes, std::size_t bufferBytes) {
    std::vector<std::uint8_t> data(std::max(bufferBytes, pixelBytes), 0x5A);
    std::memcpy(data.data(), pixels, pixelBytes);
    auto f = std::make_shared<dai::ImgFrame>();
    f->setData(std::move(data));
    f->setWidth(w);
    f->setHeight(h);
    f->setType(type);
    f->setStride(w * bpp);
    return f;
}

Frame u16Frame(const std::vector<std::uint16_t>& v, int w, int h, std::size_t extra = 0) {
    return frame(w, h, dai::ImgFrame::Type::RAW16, 2, v.data(), v.size() * 2, v.size() * 2 + extra);
}

golden::Result bytesOf(const dai::ImgFrame& f, std::size_t bytes) {
    golden::Result result;
    result.add(f.data->getData().data(), bytes);
    return result;
}

golden::Result pixelsOf(const dai::ImgFrame& f) {
    return bytesOf(f, static_cast<std::size_t>(f.getWidth()) * f.getHeight() * 2);
}

golden::Result median(int w, int h, int k) {
    auto in = u16Frame(disparity(w, h, 1, 8064), w, h, 64);
    auto out = std::make_shared<dai::ImgFrame>();
    out->setData(std::vector<std::uint8_t>(in->data->getData().size(), 0xA5));
    dai2::MedianFilter().process(*in, *out, k);
    return pixelsOf(*out);
}

golden::Result speckle(int w, int h, int range, int maxDiff, int maxValue, std::uint64_t seed) {
    auto f = u16Frame(disparity(w, h, seed, maxValue), w, h);
    dai::SpeckleFilter s;
    s.process(f, range, maxDiff);
    s.process(f, range, maxDiff);
    return pixelsOf(*f);
}

struct TemporalStep {
    float alpha;
    int delta;
    int mode;
    bool init;
};

std::vector<TemporalStep> repeat(TemporalStep s, int n) {
    std::vector<TemporalStep> v(static_cast<std::size_t>(n), s);
    for(std::size_t i = 1; i < v.size(); ++i) v[i].init = false;
    return v;
}

template <typename T>
golden::Result temporal(int w, int h, const std::vector<TemporalStep>& steps, int maxValue, std::uint64_t seed) {
    dai::TemporalFilter<T> t;
    golden::Result result;
    golden::Rng r(seed);
    for(std::size_t i = 0; i < steps.size(); ++i) {
        const auto v = disparity(w, h, seed + i / 3, maxValue);
        std::vector<T> px(v.size());
        for(std::size_t k = 0; k < v.size(); ++k) {
            const int drop = r.below(7);
            px[k] = static_cast<T>(drop == 0 ? 0.0 : v[k] + (std::is_floating_point<T>::value ? r.below(1000) / 1000.0 : r.below(3) - 1));
        }
        const auto& s = steps[i];
        if(s.init) t.Init(px.size() * sizeof(T), s.alpha, s.delta, s.mode);
        t.process(reinterpret_cast<std::uint8_t*>(px.data()), static_cast<std::size_t>(h), static_cast<std::size_t>(w));
        result.add(px.data(), px.size() * sizeof(T));
    }
    return result;
}

golden::Result spatial(int w, int h, float alpha, int delta, int iterations, int radius) {
    auto f = u16Frame(disparity(w, h, 2, 8064), w, h);
    dai::SpatialFilter s;
    s.Init(alpha, delta, iterations, radius);
    s.process(f);
    return pixelsOf(*f);
}

golden::Result decimation(int factor, DecimationMode mode) {
    const int w = 322, h = 203;
    auto in = u16Frame(disparity(w, h, 3, 8064), w, h);
    const int dw = ((w / factor) + 15) & ~15, dh = ((h / factor) + 1) & ~1;
    auto out = u16Frame(std::vector<std::uint16_t>(static_cast<std::size_t>(dw) * dh, 0x7777), dw, dh, 128);
    dai::DecimationFilter d;
    d.Init(factor, mode);
    d.process(in, out);
    return pixelsOf(*out);
}

golden::Result brightness(int w, int h, int minB, int maxB, std::size_t dispExtra, std::size_t refBytes) {
    auto disp = u16Frame(disparity(w, h, 4, 8064), w, h, dispExtra);
    golden::Rng r(5);
    std::vector<std::uint8_t> ref(refBytes);
    for(auto& b : ref) b = static_cast<std::uint8_t>(r.next());
    std::shared_ptr<const dai::ImgFrame> reference = frame(w, h, dai::ImgFrame::Type::RAW8, 1, ref.data(), ref.size(), ref.size());
    dai::BrightnessFilter().process(reference, disp, minB, maxB);
    return bytesOf(*disp, disp->data->getData().size());
}

golden::Result threshold(int minD, int maxD) {
    auto f = u16Frame(disparity(97, 61, 6, 20000), 97, 61, 32);
    dai::ThresholdFilter().process(f, minD, maxD);
    return bytesOf(*f, f->data->getData().size());
}

std::vector<golden::Case> cases() {
    return {
        {"median/k3-97x61", [] { return median(97, 61, 3); }},
        {"median/k5-320x200", [] { return median(320, 200, 5); }},
        {"speckle/r50-d384-97x61-twice", [] { return speckle(97, 61, 50, 384, 8064, 7); }},
        {"speckle/r50-d2000-negative-320x200", [] { return speckle(320, 200, 50, 2000, 65535, 8); }},
        {"temporal/u16-a0.4-d384-m3-12f", [] { return temporal<std::uint16_t>(97, 61, repeat({0.4f, 384, 3, true}, 12), 8064, 10); }},
        {"temporal/u16-a0.5-d200-modes0-8-18f",
         [] {
             std::vector<TemporalStep> s;
             for(int m = 0; m <= 8; ++m) {
                 s.push_back({0.5f, 200, m, true});
                 s.push_back({0.5f, 200, m, false});
             }
             return temporal<std::uint16_t>(97, 61, s, 8064, 11);
         }},
        {"temporal/u16-same-settings-keep-history-alpha-change-resets-16f",
         [] {
             auto s = repeat({0.4f, 96, 2, true}, 10);
             s[5].init = true;
             auto t = repeat({0.6f, 96, 2, true}, 6);
             s.insert(s.end(), t.begin(), t.end());
             return temporal<std::uint16_t>(97, 61, s, 8064, 12);
         }},
        {"temporal/f32-neuraldepth-a0.4-d3-m3-12f", [] { return temporal<float>(97, 61, repeat({0.4f, 3, 3, true}, 12), 190, 13); }},
        {"spatial/a0.5-d384-i1-r2-97x61", [] { return spatial(97, 61, 0.5f, 384, 1, 2); }},
        {"spatial/a1-d255-i2-r255-97x61", [] { return spatial(97, 61, 1.0f, 255, 2, 255); }},
        {"spatial/i0-97x61", [] { return spatial(97, 61, 0.5f, 100, 0, 2); }},
        {"decimation/f2-skip", [] { return decimation(2, PIXEL_SKIPPING); }},
        {"decimation/f2-median", [] { return decimation(2, NON_ZERO_MEDIAN); }},
        {"decimation/f3-median", [] { return decimation(3, NON_ZERO_MEDIAN); }},
        {"decimation/f2-mean", [] { return decimation(2, NON_ZERO_MEAN); }},
        {"brightness/20-235-pool-padding", [] { return brightness(97, 61, 20, 235, 4096, 97 * 61 + 4096); }},
        {"brightness/0-200-reference-too-small", [] { return brightness(97, 61, 0, 200, 64, 97 * 61); }},
        {"threshold/400-9000", [] { return threshold(400, 9000); }},
        {"threshold/0-65535-unchanged", [] { return threshold(0, 65535); }},
        {"threshold/5000-100-unchanged", [] { return threshold(5000, 100); }},
    };
}

}  // namespace

TEST_CASE("stereo_filters: the firmware filters equal the recorded hashes at each SIMD level", "[imgproc][stereo_filters]") {
    CHECK_THAT(golden::failures(cases(), DAI_IMGPROC_TEST_DATA_DIR "/stereo_filters.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("stereo_filters: the median filter takes only odd sizes up to 5", "[imgproc][stereo_filters]") {
    auto in = u16Frame(disparity(16, 8, 1, 8064), 16, 8);
    auto out = std::make_shared<dai::ImgFrame>();
    out->setData(std::vector<std::uint8_t>(in->data->getData().size()));
    REQUIRE_THROWS_WITH(dai2::MedianFilter().process(*in, *out, 4), "Median filter size must be odd");
    REQUIRE_THROWS_WITH(dai2::MedianFilter().process(*in, *out, 7), "Median filter size must be <= 5");
}

TEST_CASE("stereo_filters: a decimation factor above the frame size gives an empty frame that all filters accept", "[imgproc][stereo_filters]") {
    const auto empty = [] { return u16Frame(std::vector<std::uint16_t>(16), 16, 0, 64); };
    auto in = u16Frame(disparity(64, 48, 1, 8064), 64, 48), f = empty(), out = empty();
    dai::DecimationFilter decimation;
    decimation.Init(2000, NON_ZERO_MEDIAN);
    REQUIRE_NOTHROW(decimation.process(in, f));
    REQUIRE_NOTHROW(dai2::MedianFilter().process(*f, *out, 5));
    REQUIRE_NOTHROW(dai::SpeckleFilter().process(f, 50, 32));
    dai::SpatialFilter spatial;
    spatial.Init(0.5f, 64, 2, 2);
    REQUIRE_NOTHROW(spatial.process(f));
    dai::TemporalFilter<std::uint16_t> temporal;
    REQUIRE(temporal.Init(0, 0.4f, 64, 3) == 0);
    REQUIRE_NOTHROW(temporal.process(f->data->getData().data(), 0, 16));
    REQUIRE_NOTHROW(dai::ThresholdFilter().process(f, 100, 1000));
}

namespace {

std::vector<std::uint16_t> columns(int w, int h, std::uint16_t even, std::uint16_t odd) {
    std::vector<std::uint16_t> v(static_cast<std::size_t>(w) * h);
    for(std::size_t i = 0; i < v.size(); ++i) v[i] = (i % 2) != 0 ? odd : even;
    return v;
}

std::vector<std::uint16_t> pixels(const dai::ImgFrame& f) {
    std::vector<std::uint16_t> v(static_cast<std::size_t>(f.getWidth()) * f.getHeight());
    std::memcpy(v.data(), f.data->getData().data(), v.size() * 2);
    return v;
}

std::vector<std::uint16_t> spatialWithDelta(const std::vector<std::uint16_t>& in, int w, int h, int delta) {
    auto f = u16Frame(in, w, h);
    dai::SpatialFilter s;
    s.Init(0.5f, delta, 1, 0);
    s.process(f);
    return pixels(*f);
}

std::vector<std::uint16_t> temporalWithDelta(std::vector<std::uint16_t> first, std::vector<std::uint16_t> second, int w, int h, int delta) {
    dai::TemporalFilter<std::uint16_t> t;
    t.Init(first.size() * 2, 0.5f, delta, 0);
    t.process(reinterpret_cast<std::uint8_t*>(first.data()), static_cast<std::size_t>(h), static_cast<std::size_t>(w));
    t.process(reinterpret_cast<std::uint8_t*>(second.data()), static_cast<std::size_t>(h), static_cast<std::size_t>(w));
    return second;
}

}  // namespace

TEST_CASE("stereo_filters: a spatial delta above 255 smooths the steps that are smaller than it", "[imgproc][stereo_filters]") {
    const int w = 32, h = 16;
    const auto in = columns(w, h, 1000, 1200);
    for(const int delta : {256, 384, 300}) {
        INFO("delta " << delta);
        const auto out = spatialWithDelta(in, w, h, delta);
        CHECK(out != in);
        CHECK(out == spatialWithDelta(in, w, h, 65535));
    }
}

TEST_CASE("stereo_filters: a temporal delta above 255 blends the frames that differ by less than it", "[imgproc][stereo_filters]") {
    const int w = 32, h = 16;
    const auto first = columns(w, h, 1000, 1000), second = columns(w, h, 1200, 1200);
    for(const int delta : {256, 384, 300}) {
        INFO("delta " << delta);
        CHECK(temporalWithDelta(first, second, w, h, delta) == columns(w, h, 1100, 1100));
    }
}
