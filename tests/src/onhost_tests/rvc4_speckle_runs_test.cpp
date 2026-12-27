#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "pipeline/utilities/Image/SpeckleRuns.hpp"

TEST_CASE("RVC4 speckle filter gives the same values as OpenCV", "[SpeckleRuns]") {
    cv::RNG rng(1);
    dai::SpeckleRuns filter;
    for(int round = 0; round < 3000; ++round) {
        const int width = rng.uniform(1, round % 8 ? 90 : 700), height = rng.uniform(1, 60);
        const int levels = rng.uniform(2, 40), holes = rng.uniform(0, 90), maxSize = rng.uniform(0, 80),
                  maxDiff = round % 7 ? rng.uniform(-2, 30) : rng.uniform(0, 70000);
        const int amplitude = round % 7 ? 300 : 32000;
        cv::Mat coarse(height / 6 + 2, width / 6 + 2, CV_16S), surface;
        rng.fill(coarse, cv::RNG::UNIFORM, round % 5 ? 1 : -amplitude, round % 5 ? levels * 10 : amplitude);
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

        cv::Mat input8, expected8;
        surface.convertTo(input8, CV_8U);
        input8.setTo(0, input == 0);
        expected8 = input8.clone();
        cv::filterSpeckles(expected8, 0, maxSize, maxDiff);
        filter.run(input8.ptr<uint8_t>(), input8.step, width, height, maxSize, maxDiff);
        REQUIRE(cv::norm(expected8, input8, cv::NORM_INF) == 0);
    }
}

TEST_CASE("Speckle filter handles rows wider than 16 bit coordinates", "[SpeckleRuns]") {
    for(const int width : {65535, 65536, 65538}) {
        std::vector<int16_t> row(width, 0);
        row[width - 1] = row[width - 2] = 100;
        dai::SpeckleRuns filter;
        filter.run(row.data(), row.size() * sizeof(int16_t), width, 1, 2, 0);
        CAPTURE(width);
        REQUIRE(std::count(row.begin(), row.end(), 0) == width);
    }
}
