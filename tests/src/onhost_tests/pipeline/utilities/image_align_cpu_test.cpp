#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <opencv2/core.hpp>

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
