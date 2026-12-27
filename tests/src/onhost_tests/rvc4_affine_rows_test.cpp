#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "pipeline/utilities/Image/BilinearRemap.hpp"
#include "utilities/AffineRows.hpp"

// Random pictures, sizes, angles, scales and offsets
TEST_CASE("RVC4 affine warp gives the same bytes as OpenCV", "[AffineRows]") {
    cv::RNG rng(1);
    for(int round = 0; round < 3000; ++round) {
        const int limit = round % 8 ? 90 : 700;
        const int width = rng.uniform(1, limit), height = rng.uniform(1, 60), outWidth = rng.uniform(1, limit), outHeight = rng.uniform(1, 40);
        const int channels = rng.uniform(1, 4);
        cv::Mat padded(height, width + rng.uniform(0, 9), CV_8UC(channels));
        rng.fill(padded, cv::RNG::UNIFORM, 0, 256);
        const cv::Mat input = padded(cv::Rect(0, 0, width, height));
        const uint8_t border[3] = {uint8_t(rng.uniform(0, 256)), uint8_t(rng.uniform(0, 256)), uint8_t(rng.uniform(0, 256))};
        const double angle = rng.uniform(-3.2, 3.2), scale = rng.uniform(.3, 3.);
        const cv::Mat matrix = (cv::Mat_<double>(2, 3) << scale * std::cos(angle),
                                -scale * std::sin(angle),
                                rng.uniform(-50., 150.),
                                scale * std::sin(angle),
                                scale * std::cos(angle),
                                rng.uniform(-50., 150.));

        cv::Mat expected, output(outHeight, outWidth, input.type());
        // INTER_AREA is what ImageManip passes; cv::warpAffine takes it as INTER_LINEAR
        cv::warpAffine(input, expected, matrix, {outWidth, outHeight}, cv::INTER_AREA, cv::BORDER_CONSTANT, cv::Scalar(border[0], border[1], border[2]));
        const dai::detail::RemapSource source{input.data, int64_t(input.step), width, height, border};
        const dai::gate::AffinePositions affine(matrix.ptr<double>(), outWidth);
        std::vector<int16_t> positions(2 * outWidth);
        std::vector<uint16_t> fractions(outWidth);
        for(int y = 0; y < outHeight; ++y) {
            affine.row(y, outWidth, positions.data(), fractions.data());
            dai::detail::remapRow(channels, source, positions.data(), fractions.data(), output.ptr(y), outWidth);
        }
        INFO("round " << round << ": " << width << "x" << height << " to " << outWidth << "x" << outHeight << ", angle " << angle << ", scale " << scale);
        REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
    }
}
