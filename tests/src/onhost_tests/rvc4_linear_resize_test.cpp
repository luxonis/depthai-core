#include <catch2/catch_test_macros.hpp>
#include <opencv2/imgproc.hpp>

#include "utilities/LinearResize.hpp"

#if defined(__aarch64__) && CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR == 5 && CV_VERSION_REVISION == 5
constexpr int kMinChannels = 1;
#else
constexpr int kMinChannels = 2;  // Only the OpenCV of the camera rounds one channel the way the firmware repeats
#endif

TEST_CASE("RVC4 linear resize gives the same bytes as OpenCV", "[LinearResize]") {
    cv::RNG rng(1);
    int supported = 0, total = 0;
    const auto compare = [&](cv::Size from, cv::Size to, int channels) {
        cv::Mat padded(from.height, from.width + rng.uniform(0, 9), CV_8UC(channels));
        rng.fill(padded, cv::RNG::UNIFORM, 0, 256);
        if(rng.uniform(0, 4) == 0) cv::threshold(padded.reshape(1), padded.reshape(1), 127, 255, cv::THRESH_BINARY);
        const cv::Mat input = padded(cv::Rect({0, 0}, from));
        cv::Mat expected, paddedOutput(to.height, to.width + rng.uniform(1, 9), input.type(), cv::Scalar(7, 7));
        cv::Mat output = paddedOutput(cv::Rect({0, 0}, to));
        const cv::Mat behind = paddedOutput.colRange(to.width, paddedOutput.cols);
        ++total;
        if(!dai::gate::resizeLinear(input, output)) return;
        ++supported;
        cv::resize(input, expected, to);
        INFO(from << " to " << to << ", " << channels << " channels");
        REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
        REQUIRE(cv::countNonZero(behind.reshape(1) != 7) == 0);
    };
    for(int channels = kMinChannels; channels <= 2; ++channels) {
        compare({1280, 720}, {1280, 730}, channels);
        compare({1920, 1080}, {1280, 720}, channels);
        compare({4000, 3000}, {1332, 1000}, channels);
        for(int round = 0; round < 2000; ++round) {
            const int limit = round % 8 ? 90 : 700;
            const cv::Size from(rng.uniform(1, limit), rng.uniform(1, limit)), to(rng.uniform(1, limit), rng.uniform(1, limit));
            compare(from, to, channels);
            compare(from, {from.width, to.height}, channels);
            compare(to * 2, to, channels);
        }
    }
    INFO(supported << " of " << total << " sizes are supported");
    REQUIRE(supported * 4 > total * 3);
}
