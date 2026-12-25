#include <catch2/catch_test_macros.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "utilities/BilinearRemap.hpp"

// Random pictures, sizes and maps, also with positions far outside of the picture
TEST_CASE("RVC4 bilinear remap gives the same bytes as OpenCV", "[BilinearRemap]") {
    cv::RNG rng(1);
    for(int round = 0; round < 3000; ++round) {
        const int limit = round % 8 ? 90 : 700;
        const int width = rng.uniform(1, limit), height = rng.uniform(1, 60), outWidth = rng.uniform(1, limit), outHeight = rng.uniform(1, 40);
        const int channels = rng.uniform(1, 3);
        cv::Mat padded(height, width + rng.uniform(0, 9), CV_8UC(channels));
        rng.fill(padded, cv::RNG::UNIFORM, 0, 256);
        const cv::Mat input = padded(cv::Rect(0, 0, width, height));
        const uint8_t border[2] = {uint8_t(rng.uniform(0, 256)), uint8_t(rng.uniform(0, 256))};

        cv::Mat xy(outHeight, outWidth, CV_16SC2), frac(outHeight, outWidth, CV_16U);
        rng.fill(frac, cv::RNG::UNIFORM, 0, 1024);
        if(rng.uniform(0, 3) == 0) {
            rng.fill(xy, cv::RNG::UNIFORM, -32768, 32768);
        } else {
            const double scaleX = rng.uniform(.2, 1.5) * width / outWidth, scaleY = rng.uniform(.2, 1.5) * height / outHeight;
            for(int y = 0; y < outHeight; ++y) {
                for(int x = 0; x < outWidth; ++x) {
                    xy.at<cv::Vec2s>(y, x) = cv::Vec2s(short(x * scaleX + rng.uniform(-2, 3)), short(y * scaleY + rng.uniform(-2, 3)));
                }
            }
        }

        cv::Mat expected, output(outHeight, outWidth, input.type());
        cv::remap(input, expected, xy, frac, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(border[0], border[1]));
        const dai::gate::Src source{input.data, int64_t(input.step), width, height, border};
        for(int y = 0; y < outHeight; ++y) {
            dai::gate::remapRow(channels, source, xy.ptr<int16_t>(y), frac.ptr<uint16_t>(y), output.ptr(y), outWidth);
        }
        INFO("round " << round << ": " << width << "x" << height << " to " << outWidth << "x" << outHeight << ", channels " << channels);
        REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
    }
}
