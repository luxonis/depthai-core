#include <catch2/catch_test_macros.hpp>
#include <opencv2/imgproc.hpp>

#include "pipeline/node/StereoDepth/MedianFilter/Median16.hpp"

// Random pictures and sizes, with the rows split in two parts as threads would do it
TEST_CASE("RVC4 16 bit median gives the same values as OpenCV", "[Median16]") {
    cv::RNG rng(1);
    for(int round = 0; round < 3000; ++round) {
        const int width = rng.uniform(1, round % 8 ? 90 : 700), height = rng.uniform(1, 60);
        cv::Mat padded(height, width + rng.uniform(0, 9), CV_16U);
        rng.fill(padded, cv::RNG::UNIFORM, 0, round % 3 ? 65536 : 6);
        const cv::Mat input = padded(cv::Rect(0, 0, width, height));
        const dai::gate::median16::Img16 source{input.ptr<uint16_t>(), int64_t(input.step), width, height};
        const int split = rng.uniform(0, height + 1);
        for(const int size : {3, 5}) {
            cv::Mat expected, output(height, width, CV_16U);
            cv::medianBlur(input, expected, size);
            const auto run = size == 3 ? dai::gate::median16::median3x3 : dai::gate::median16::median5x5;
            if(split > 0) run(source, output.ptr<uint16_t>(), output.step, 0, split);
            if(split < height) run(source, output.ptr<uint16_t>(), output.step, split, height);
            INFO("round " << round << ": " << width << "x" << height << ", median " << size << ", split at row " << split);
            REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
        }
    }
}
