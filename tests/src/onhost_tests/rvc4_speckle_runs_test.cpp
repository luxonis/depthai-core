#include <catch2/catch_test_macros.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "pipeline/node/StereoDepth/SpeckleFilter/SpeckleRuns.hpp"

// Random surfaces with holes and noise, random size and difference limits. The filter object is used again, as in the firmware
TEST_CASE("RVC4 speckle filter gives the same values as OpenCV", "[SpeckleRuns]") {
    cv::RNG rng(1);
    dai::gate::Speckle filter;
    for(int round = 0; round < 3000; ++round) {
        const int width = rng.uniform(1, round % 8 ? 90 : 700), height = rng.uniform(1, 60);
        const int levels = rng.uniform(2, 40), holes = rng.uniform(0, 90), maxSize = rng.uniform(0, 80), maxDiff = rng.uniform(0, 30);
        cv::Mat coarse(height / 6 + 2, width / 6 + 2, CV_16S), surface;
        rng.fill(coarse, cv::RNG::UNIFORM, round % 5 ? 1 : -300, round % 5 ? levels * 10 : 300);
        cv::resize(coarse, surface, {width, height}, 0, 0, round % 2 ? cv::INTER_NEAREST : cv::INTER_LINEAR);
        cv::Mat input(height, width + rng.uniform(0, 9), CV_16S, cv::Scalar(0));
        input = input(cv::Rect(0, 0, width, height));
        for(int y = 0; y < height; ++y) {
            for(int x = 0; x < width; ++x) {
                input.at<short>(y, x) = rng.uniform(0, 100) < holes ? 0 : short(surface.at<short>(y, x) + rng.uniform(-3, 4));
            }
        }

        cv::Mat expected = input.clone();
        cv::filterSpeckles(expected, 0, maxSize, maxDiff);
        filter.run(input.ptr<int16_t>(), input.step, width, height, maxSize, maxDiff);
        INFO("round " << round << ": " << width << "x" << height << ", size limit " << maxSize << ", difference limit " << maxDiff);
        REQUIRE(cv::norm(expected, input, cv::NORM_INF) == 0);
    }
}
