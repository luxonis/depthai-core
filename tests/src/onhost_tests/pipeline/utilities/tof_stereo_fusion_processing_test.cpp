#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <cstdint>
#include <opencv2/core.hpp>
#include <random>
#include <vector>

#include "pipeline/utilities/ToFStereoFusion/ToFStereoFusionProcessing.hpp"

namespace {

using Processor = dai::detail::ToFStereoFusionProcessor;
constexpr float kFocalBaseline = 60000.0f;
constexpr float kDisparityScale = 256.0f / 65535.0f;
constexpr size_t kCells = static_cast<size_t>(Processor::kLowWidth) * Processor::kLowHeight;
constexpr size_t kHalfPixels = static_cast<size_t>(Processor::kHalfWidth) * Processor::kHalfHeight;

struct SerialExecutor {
    template <typename Body>
    void operator()(const cv::Range& range, const Body& body, double) const {
        body(range);
    }
};

struct Fixture {
    Fixture() {
        processor.setFocalBaseline(kFocalBaseline);
    }
    void pack() {
        processor.pack(depth, confidence, {disparity.data(), geometry.data(), cellConfidence.data(), histogram.data()}, executor);
    }
    void compose(uint8_t threshold, const cv::Rect& region = {0, 0, Processor::kWidth, Processor::kHeight}) {
        fusedDepth.create(region.size(), CV_16UC1);
        fusedConfidence.create(region.size(), CV_8UC1);
        processor.compose({{low.data(), kDisparityScale, 0.0f}, {head.data(), 0.001f, 32768.0f}, {halfConfidence.data(), 1.0f / 65535.0f, 0.0f}},
                          threshold,
                          region,
                          fusedDepth,
                          fusedConfidence,
                          executor);
    }
    void setAlphaLogit(uint16_t value) {
        for(size_t i = 0; i < kHalfPixels; ++i) std::fill_n(head.begin() + i * Processor::kHeadChannels, 4, value);
    }

    Processor processor;
    SerialExecutor executor;
    cv::Mat depth{Processor::kToFHeight, Processor::kToFWidth, CV_16UC1, cv::Scalar(2000)};  // 30 px
    cv::Mat confidence{Processor::kToFHeight, Processor::kToFWidth, CV_8UC1, cv::Scalar(230)};
    std::vector<uint16_t> disparity = std::vector<uint16_t>(kCells, 1);
    std::vector<uint8_t> geometry = std::vector<uint8_t>(kCells * Processor::kGeometryChannels, 1);
    std::vector<uint8_t> cellConfidence = std::vector<uint8_t>(kCells, 1);
    std::vector<uint8_t> histogram = std::vector<uint8_t>(kCells * Processor::kHistogramBins, 1);
    std::vector<uint16_t> low = std::vector<uint16_t>(kCells, static_cast<uint16_t>(20.0f / kDisparityScale));
    std::vector<uint16_t> head = std::vector<uint16_t>(kHalfPixels * Processor::kHeadChannels, 32768);
    std::vector<uint16_t> halfConfidence = std::vector<uint16_t>(kHalfPixels, 32768);
    cv::Mat fusedDepth, fusedConfidence;
};

}  // namespace

TEST_CASE("ToF-stereo fusion packs the ToF depth and confidence of a cell") {
    Fixture f;
    f.pack();
    CHECK(f.disparity[0] * kDisparityScale == Catch::Approx(30.0f).margin(0.01));
    CHECK(std::vector<uint8_t>(f.geometry.begin(), f.geometry.begin() + 6) == std::vector<uint8_t>{255, 0, 255, 0, 0, 0});
    CHECK(f.cellConfidence[0] == 230);                          // The linear confidence of the ToF sensor
    for(int bin = 0; bin < Processor::kHistogramBins; ++bin) {  // 30 px is halfway between the bins at 28 px and 32 px
        CHECK(f.histogram[bin] == ((bin == 7 || bin == 8) ? Catch::Approx(115.0).margin(1.0) : Catch::Approx(0.0)));
    }
}

TEST_CASE("ToF-stereo fusion leaves no histogram bins of the last frame in a reused buffer") {
    Fixture reused, fresh;
    reused.pack();  // 30 px: bins 7 and 8
    for(auto* f : {&reused, &fresh}) {
        f->depth.setTo(1000);                             // 60 px: bin 15
        f->depth(cv::Rect(0, 0, 64, 64)).setTo(0);        // No ToF depth
        f->depth(cv::Rect(100, 100, 64, 64)).setTo(319);  // 188 px, the maximum: the last bin
        f->pack();
    }
    CHECK(reused.histogram == fresh.histogram);
    CHECK(reused.histogram[7] == 0);
    reused.pack();
    CHECK(reused.histogram == fresh.histogram);
}

TEST_CASE("ToF-stereo fusion composes the same depth without the confidence image") {
    const auto threshold = GENERATE(uint8_t{0}, uint8_t{100}, uint8_t{200});  // The confidence of the fixture is 128
    const cv::Rect region(3, 5, 1001, 301);                                   // Pixels before and after the blocks of 8
    Fixture with, without;
    with.pack();
    without.pack();
    with.compose(threshold, region);
    without.fusedDepth.create(region.size(), CV_16UC1);
    without.processor.compose(
        {{without.low.data(), kDisparityScale, 0.0f}, {without.head.data(), 0.001f, 32768.0f}, {without.halfConfidence.data(), 1.0f / 65535.0f, 0.0f}},
        threshold,
        region,
        without.fusedDepth,
        without.fusedConfidence,
        without.executor);
    CHECK(without.fusedConfidence.empty());
    CHECK(cv::norm(with.fusedDepth, without.fusedDepth, cv::NORM_INF) == 0);
    CHECK((cv::countNonZero(with.fusedDepth) > 0) == (threshold <= 128));
}

TEST_CASE("ToF-stereo fusion gives a low-confidence outlier almost no weight") {
    Fixture f;
    f.depth.at<uint16_t>(0, 0) = 500;  // 120 px
    f.confidence.at<uint8_t>(0, 0) = 25;
    f.pack();
    CHECK(f.disparity[0] * kDisparityScale == Catch::Approx(30.0f).margin(0.5));
}

TEST_CASE("ToF-stereo fusion does not use missing or too near ToF depth") {
    const auto unusable = GENERATE(uint16_t{0}, uint16_t{299});
    Fixture f;
    f.depth.setTo(unusable);
    f.setAlphaLogit(65535);
    f.pack();
    CHECK(cv::countNonZero(cv::Mat(f.disparity)) == 0);
    CHECK(cv::countNonZero(cv::Mat(f.geometry)) == 0);
    CHECK(cv::countNonZero(cv::Mat(f.cellConfidence)) == 0);
    CHECK(cv::countNonZero(cv::Mat(f.histogram)) == 0);
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(400, 640) == Catch::Approx(3000).margin(2));  // Stereo only: 20 px
}

TEST_CASE("ToF-stereo fusion blends ToF and stereo disparity with the network weight") {
    Fixture f;
    f.pack();
    f.setAlphaLogit(65535);
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(400, 640) == Catch::Approx(2000).margin(1));
    f.setAlphaLogit(0);
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(400, 640) == Catch::Approx(3000).margin(2));
    f.setAlphaLogit(32768);  // Equal weights: 25 px
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(400, 640) == Catch::Approx(2400).margin(2));
}

TEST_CASE("ToF-stereo fusion applies the residual of each subpixel") {
    Fixture f;
    f.setAlphaLogit(0);
    f.pack();
    const size_t pixel = (static_cast<size_t>(200) * Processor::kHalfWidth + 320) * Processor::kHeadChannels;
    f.head[pixel + 5 + 1] = 32768 + 2000;   // +2 px at x = 641, y = 400
    f.head[pixel + 5 + 2] = 32768 + 30000;  // Limited to +4 px at x = 640, y = 401
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(400, 640) == Catch::Approx(3000).margin(2));
    CHECK(f.fusedDepth.at<uint16_t>(400, 641) == Catch::Approx(60000.0 / 22).margin(2));
    CHECK(f.fusedDepth.at<uint16_t>(401, 640) == Catch::Approx(60000.0 / 24).margin(2));
}

TEST_CASE("ToF-stereo fusion thresholds depth and keeps the confidence") {
    Fixture f;
    f.pack();
    f.compose(128);
    CHECK(cv::countNonZero(f.fusedDepth) == Processor::kWidth * Processor::kHeight);
    f.compose(129);
    CHECK(cv::countNonZero(f.fusedDepth) == 0);
    CHECK(f.fusedConfidence.at<uint8_t>(0, 0) == 128);
    CHECK(Processor::confidenceThresholdToU8(0.0f) == 0);
    CHECK(Processor::confidenceThresholdToU8(0.5f) == 112);
    CHECK(Processor::confidenceThresholdToU8(1.0f) == 255);
}

TEST_CASE("ToF-stereo fusion composes a region like the same part of the full image") {
    Fixture f;
    for(size_t i = 0; i < f.low.size(); ++i) f.low[i] = static_cast<uint16_t>(3000 + i % 4000);
    f.pack();
    f.compose(0);
    const cv::Rect region(101, 53, 640, 333);
    const cv::Mat expected = f.fusedDepth(region).clone();
    f.fusedDepth.release();
    f.compose(0, region);
    CHECK(cv::norm(f.fusedDepth, expected, cv::NORM_INF) == 0);
}

TEST_CASE("ToF-stereo fusion gives the same result for blocks of pixels and for single pixels") {
    Fixture f;
    std::mt19937 random(7);
    const auto fill = [&random](auto& values, int low, int high) {
        std::uniform_int_distribution<int> distribution(low, high);
        for(auto& value : values) value = static_cast<std::decay_t<decltype(value)>>(distribution(random));
    };
    fill(f.low, 0, 65535);
    fill(f.head, 0, 65535);
    fill(f.halfConfidence, 0, 65535);
    cv::theRNG().state = 7;
    cv::randu(f.depth, 250, 9000);
    cv::randu(f.confidence, 0, 256);
    f.depth(cv::Rect(150, 100, 200, 150)).setTo(0);  // No ToF support
    for(int y = 0; y < f.depth.rows; y += 3) {
        for(int x = y % 5; x < f.depth.cols; x += 5) f.depth.at<uint16_t>(y, x) = 0;
    }
    f.pack();
    const uint8_t threshold = GENERATE(uint8_t{0}, uint8_t{112});
    f.compose(threshold);
    const cv::Mat blockDepth = f.fusedDepth.clone(), blockConfidence = f.fusedConfidence.clone();
    CHECK(cv::countNonZero(blockDepth) > Processor::kWidth * Processor::kHeight / 4);

    constexpr int kNarrow = 7;  // Too narrow for a block of 8 pixels
    for(int x = 0; x < Processor::kWidth; x += kNarrow) {
        const cv::Rect strip(x, 0, std::min(kNarrow, Processor::kWidth - x), Processor::kHeight);
        f.fusedDepth.release();
        f.fusedConfidence.release();
        f.compose(threshold, strip);
        REQUIRE(cv::norm(f.fusedDepth, blockDepth(strip), cv::NORM_INF) <= 1);
        REQUIRE(cv::norm(f.fusedConfidence, blockConfidence(strip), cv::NORM_INF) <= 1);
    }
}

TEST_CASE("ToF-stereo fusion fills holes of the ToF depth near measured pixels only") {
    Fixture f;
    f.depth.setTo(0);
    f.depth(cv::Rect(0, 0, 320, Processor::kToFHeight)).setTo(2000);  // Left half: 30 px
    f.depth(cv::Rect(100, 100, 2, 2)).setTo(0);                       // A hole in it
    f.setAlphaLogit(65535);
    f.pack();
    f.compose(0);
    CHECK(f.fusedDepth.at<uint16_t>(201, 201) == Catch::Approx(2000).margin(1));  // The hole has the ToF depth of its block
    CHECK(f.fusedDepth.at<uint16_t>(400, 300) == Catch::Approx(2000).margin(1));
    CHECK(f.fusedDepth.at<uint16_t>(400, 700) == Catch::Approx(3000).margin(2));  // More than the support away from ToF depth: stereo only
}

TEST_CASE("ToF-stereo fusion takes the ToF depth at the size of the 1024x640 network") {
    using Small = dai::detail::ToFStereoFusionProcessorOf<1024, 640>;
    const size_t cells = static_cast<size_t>(Small::kLowWidth) * Small::kLowHeight;
    const size_t halfPixels = static_cast<size_t>(Small::kHalfWidth) * Small::kHalfHeight;
    REQUIRE(cv::Size(Small::kToFWidth, Small::kToFHeight) == cv::Size(512, 320));
    REQUIRE(cv::Size(Small::kLowWidth, Small::kLowHeight) == cv::Size(256, 160));

    Small processor;
    SerialExecutor executor;
    processor.setFocalBaseline(0.8f * kFocalBaseline);  // The focal length of the smaller image
    const cv::Mat depth(Small::kToFHeight, Small::kToFWidth, CV_16UC1, cv::Scalar(2000));
    const cv::Mat confidence(Small::kToFHeight, Small::kToFWidth, CV_8UC1, cv::Scalar(230));
    std::vector<uint16_t> disparity(cells, 1);
    std::vector<uint8_t> geometry(cells * Small::kGeometryChannels, 1), cellConfidence(cells, 1), histogram(cells * Small::kHistogramBins, 1);
    processor.pack(depth, confidence, {disparity.data(), geometry.data(), cellConfidence.data(), histogram.data()}, executor);
    CHECK(disparity.front() * kDisparityScale == Catch::Approx(24.0f).margin(0.01));
    CHECK(disparity.back() * kDisparityScale == Catch::Approx(24.0f).margin(0.01));

    const std::vector<uint16_t> low(cells, static_cast<uint16_t>(20.0f / kDisparityScale));                 // Stereo alone gives 2400 mm
    std::vector<uint16_t> head(halfPixels * Small::kHeadChannels, 32768);                                   // No residual
    for(size_t i = 0; i < halfPixels; ++i) std::fill_n(head.begin() + i * Small::kHeadChannels, 4, 65535);  // The ToF disparity has all the weight
    const std::vector<uint16_t> halfConfidence(halfPixels, 65535);
    cv::Mat fusedDepth(Small::kHeight, Small::kWidth, CV_16UC1), fusedConfidence(Small::kHeight, Small::kWidth, CV_8UC1);
    processor.compose({{low.data(), kDisparityScale, 0.0f}, {head.data(), 0.001f, 32768.0f}, {halfConfidence.data(), 1.0f / 65535.0f, 0.0f}},
                      0,
                      {0, 0, Small::kWidth, Small::kHeight},
                      fusedDepth,
                      fusedConfidence,
                      executor);
    double nearest = 0.0, farthest = 0.0;
    cv::minMaxLoc(fusedDepth, &nearest, &farthest);
    CHECK(nearest == Catch::Approx(2000).margin(2));
    CHECK(farthest == Catch::Approx(2000).margin(2));
    CHECK(cv::countNonZero(fusedConfidence) == Small::kWidth * Small::kHeight);
}
