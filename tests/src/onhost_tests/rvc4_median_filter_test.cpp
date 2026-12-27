#include <algorithm>
#include <catch2/catch_test_macros.hpp>
#include <opencv2/imgproc.hpp>

#include "pipeline/node/StereoDepth/MedianFilter/MedianFilter.hpp"

TEST_CASE("RVC4 median filter gives the same values as OpenCV", "[MedianFilter]") {
    cv::RNG rng(1);
    dai2::MedianFilter filter;
    for(int round = 0; round < 2000; ++round) {
        const bool wholeVectors = round % 4 != 0;
        const int width = wholeVectors ? 8 * rng.uniform(1, 40) : rng.uniform(1, 90), height = wholeVectors ? 2 * rng.uniform(1, 30) : rng.uniform(1, 60);
        cv::Mat input(height, width, CV_16U), expected;
        rng.fill(input, cv::RNG::UNIFORM, 0, round % 3 ? 65536 : 6);
        for(const int size : {3, 5}) {
            cv::medianBlur(input, expected, size);
            auto frame = std::make_shared<dai::ImgFrame>();
            frame->setWidth(width);
            frame->setHeight(height);
            frame->setData(std::vector<uint8_t>(input.datastart, input.dataend));
            dai::ImgFrame output;
            output.setData(std::vector<uint8_t>(frame->getData().size()));
            filter.process(*frame, output, size);
            INFO("round " << round << ": " << width << "x" << height << ", median " << size);
            REQUIRE(std::equal(expected.datastart, expected.dataend, output.getData().begin()));
        }
    }
}
