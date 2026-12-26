#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <limits>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"

namespace {

cv::Mat remapped(int interpolation) {
    cv::Mat source32(6, 6, CV_32F);
    for(int y = 0; y < source32.rows; y++) {
        for(int x = 0; x < source32.cols; x++) source32.at<float>(y, x) = 10.0f * static_cast<float>(x) + static_cast<float>(y);
    }
    cv::Mat source;
    source32.convertTo(source, CV_16F);
    const cv::Mat mapX = (cv::Mat_<float>(1, 3) << 2.25f, 2.0f, 9.0f);  // between two pixels, on a pixel, outside the source
    const cv::Mat mapY = (cv::Mat_<float>(1, 3) << 2.0f, 2.0f, 2.0f);
    cv::Mat output(1, 3, CV_16F);
    dai::detail::remapGrayF16(source, output, mapX, mapY, interpolation);
    cv::Mat output32;
    output.convertTo(output32, CV_32F);
    return output32;
}

}  // namespace

// Align remapped GRAYF16 with nearest neighbour whatever interpolation was set
TEST_CASE("Align remaps GRAYF16 with the set interpolation and NaN outside the source", "[Align]") {
    const auto nearest = remapped(cv::INTER_NEAREST);
    CHECK(nearest.at<float>(0, 0) == 22.0f);
    CHECK(nearest.at<float>(0, 1) == 22.0f);
    CHECK(std::isnan(nearest.at<float>(0, 2)));

    const auto bilinear = remapped(cv::INTER_LINEAR);
    CHECK(bilinear.at<float>(0, 0) == 24.5f);
    CHECK(bilinear.at<float>(0, 1) == 22.0f);
    CHECK(std::isnan(bilinear.at<float>(0, 2)));

    const auto bicubic = remapped(cv::INTER_CUBIC);
    CHECK(bicubic.at<float>(0, 1) == 22.0f);
    CHECK(std::isnan(bicubic.at<float>(0, 2)));
}

TEST_CASE("Align gathers a depth group frame through the composed offset map and directly through the maps", "[Align]") {
    constexpr int kDepthStride = 5;
    const cv::Size alignedSize(3, 2);
    const std::vector<std::ptrdiff_t> alignedOffsets = {0, 1, 2, 3, -1, 5};
    const cv::Mat shiftSources = (cv::Mat_<int>(2, 3) << 1, dai::detail::kNoShiftSource, 2, 5, 4, 3);
    const std::vector<std::ptrdiff_t> rectifiedOffsets = {0, 3, kDepthStride + 2, -1, 1, 2 * kDepthStride + 3};

    for(const int frameStride : {kDepthStride, 8}) {
        CAPTURE(frameStride);
        std::vector<uint8_t> source(3 * frameStride, 255);
        for(int y = 0; y < 3; ++y) {
            for(int x = 0; x < 4; ++x) source[y * frameStride + x] = static_cast<uint8_t>(10 * (y + 1) + x);
        }
        const auto rectifiedFrameOffsets = dai::detail::restrideOffsets(rectifiedOffsets, kDepthStride, frameStride);
        CHECK(rectifiedFrameOffsets == std::vector<int32_t>{0, 3, frameStride + 2, -1, 1, 2 * frameStride + 3});
        const dai::detail::ShiftedSourceMaps maps{alignedOffsets, shiftSources, rectifiedFrameOffsets};
        const cv::Mat expected = (cv::Mat_<uint8_t>(2, 3) << 13, 0, 22, 33, 0, 0);

        std::vector<int32_t> offsets;
        dai::detail::composeSourceOffsets(maps, alignedSize, offsets);
        cv::Mat throughComposedMap(alignedSize, CV_8UC1);
        dai::detail::gatherPlane(source.data(), throughComposedMap, offsets);
        CHECK(cv::norm(throughComposedMap, expected, cv::NORM_INF) == 0);

        cv::Mat throughMaps(alignedSize, CV_8UC1);
        dai::detail::gatherPlaneThroughMaps(source.data(), throughMaps, maps);
        CHECK(cv::norm(throughMaps, expected, cv::NORM_INF) == 0);
    }
}

TEST_CASE("Stored nearest positions give the same values as cv::remap", "[Align]") {
    const cv::Size sourceSize(97, 61), outputSize(83, 70);
    cv::Mat mapX(outputSize, CV_32F), mapY(outputSize, CV_32F);
    cv::RNG random(3);
    random.fill(mapX, cv::RNG::UNIFORM, -4.0, sourceSize.width + 4.0);
    random.fill(mapY, cv::RNG::UNIFORM, -4.0, sourceSize.height + 4.0);
    for(int x = 0; x < outputSize.width; ++x) {  // Halves, the last pixel and positions just outside
        mapX.at<float>(0, x) = 0.5f * static_cast<float>(x) - 2.0f;
        mapY.at<float>(0, x) = 2.5f;
        mapX.at<float>(1, x) = static_cast<float>(sourceSize.width) - 0.25f * static_cast<float>(x);
        mapY.at<float>(1, x) = static_cast<float>(sourceSize.height) - 0.5f - 0.5f * static_cast<float>(x % 3);
    }
    mapX.at<float>(2, 0) = std::numeric_limits<float>::quiet_NaN();
    mapY.at<float>(2, 1) = std::numeric_limits<float>::infinity();
    mapX.at<float>(2, 2) = 1e9f;
    mapX.at<float>(2, 3) = -1e9f;

    for(const int type : {CV_8UC1, CV_16UC1}) {
        cv::Mat padded(sourceSize.height, sourceSize.width + 5, type);  // The offsets must follow the stride, not the width
        random.fill(padded, cv::RNG::UNIFORM, 1, 250);
        const cv::Mat source = padded(cv::Rect(0, 0, sourceSize.width, sourceSize.height));
        cv::Mat expected, output(outputSize, type, cv::Scalar(77));
        cv::remap(source, expected, mapX, mapY, cv::INTER_NEAREST, cv::BORDER_CONSTANT, 0);
        dai::detail::gatherImage(source, output, dai::detail::nearestOffsets(mapX, mapY, sourceSize, source.step1()));
        CHECK(cv::norm(expected, output, cv::NORM_INF) == 0);
    }
}
