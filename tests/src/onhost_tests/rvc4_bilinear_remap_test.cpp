#include <catch2/catch_test_macros.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

#include "pipeline/utilities/Image/RemapMaps.hpp"

// Random pictures, sizes and maps, also with positions far outside of the picture, for both borders
TEST_CASE("RVC4 bilinear remap gives the same bytes as OpenCV", "[BilinearRemap]") {
    cv::RNG rng(1);
    for(int round = 0; round < 3000; ++round) {
        const int limit = round % 8 ? 90 : 700;
        const int width = rng.uniform(1, limit), height = rng.uniform(1, 60), outWidth = rng.uniform(1, limit), outHeight = rng.uniform(1, 40);
        const int channels = rng.uniform(1, 4);
        cv::Mat padded(height, width + rng.uniform(0, 9), CV_8UC(channels));
        rng.fill(padded, cv::RNG::UNIFORM, 0, 256);
        const cv::Mat input = padded(cv::Rect(0, 0, width, height));
        const uint8_t border[3] = {uint8_t(rng.uniform(0, 256)), uint8_t(rng.uniform(0, 256)), uint8_t(rng.uniform(0, 256))};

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

        for(const bool reflect : {false, true}) {
            if(reflect && channels != 3) continue;
            cv::Mat expected, output(outHeight, outWidth, input.type());
            cv::remap(
                input, expected, xy, frac, cv::INTER_LINEAR, reflect ? cv::BORDER_REFLECT : cv::BORDER_CONSTANT, cv::Scalar(border[0], border[1], border[2]));
            const dai::detail::RemapSource source{input.data, int64_t(input.step), width, height, border};
            for(int y = 0; y < outHeight; ++y) {
                if(reflect) {
                    dai::detail::remapRow<3, true>(source, xy.ptr<int16_t>(y), frac.ptr<uint16_t>(y), output.ptr(y), outWidth);
                } else {
                    dai::detail::remapRow(channels, source, xy.ptr<int16_t>(y), frac.ptr<uint16_t>(y), output.ptr(y), outWidth);
                }
            }
            INFO("round " << round << ": " << width << "x" << height << " to " << outWidth << "x" << outHeight << ", channels " << channels << ", reflect "
                          << reflect);
            REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
        }
    }
}

// Align and ImageAlign keep their maps between frames: the second frame must not differ from a new calculation, also after the maps change
TEST_CASE("RVC4 frame maps give the same bytes as OpenCV with float maps", "[BilinearRemap]") {
    cv::RNG rng(2);
    const auto check = [&](dai::detail::PlaneMaps& maps, const cv::Mat& mapX, const cv::Mat& mapY, cv::Size inputSize) {
        for(const int channels : {1, 2, 3}) {
            for(const auto interpolation : {cv::INTER_LINEAR, cv::INTER_NEAREST, cv::INTER_CUBIC}) {
                cv::Mat input(inputSize, CV_8UC(channels)), expected, output;
                rng.fill(input, cv::RNG::UNIFORM, 0, 256);
                const cv::Scalar border(128, 7, 255);
                cv::remap(input, expected, mapX, mapY, interpolation, cv::BORDER_CONSTANT, border);
                maps.remap(input, output, interpolation, border);
                CAPTURE(inputSize.width, inputSize.height, mapX.cols, mapX.rows, channels, int(interpolation));
                REQUIRE(output.size() == expected.size());
                REQUIRE(cv::norm(expected, output, cv::NORM_INF) == 0);
            }
        }
    };
    cv::Mat mapX, mapY;
    dai::detail::FrameMaps maps;
    for(const cv::Size size : {cv::Size(3840, 2160), cv::Size(1920, 1200), cv::Size(1280, 800), cv::Size(1280, 800), cv::Size(642, 402), cv::Size(2, 2)}) {
        const cv::Size inputSize(1280, 800);
        const cv::Matx33d camera(800, 0, 640, 0, 800, 400, 0, 0, 1), target(size.width * .6, 0, size.width / 2., 0, size.width * .6, size.height / 2., 0, 0, 1);
        cv::Matx33d rotation;
        cv::Rodrigues(cv::Vec3d(rng.uniform(-.3, .3), rng.uniform(-.3, .3), rng.uniform(-.3, .3)), rotation);
        cv::initUndistortRectifyMap(camera, cv::Vec4d(-.2, .05, .001, .001), rotation, target, size, CV_32FC1, mapX, mapY);
        mapX.copyTo(maps.full.x);
        mapY.copyTo(maps.full.y);
        maps.valuesChanged();

        cv::Mat chromaX, chromaY;
        cv::resize(mapX, chromaX, size / 2, 0, 0, cv::INTER_NEAREST);
        cv::resize(mapY, chromaY, size / 2, 0, 0, cv::INTER_NEAREST);
        for(int frame = 0; frame < 2; ++frame) {
            check(maps.full, mapX, mapY, inputSize);
            check(maps.chroma(), chromaX * 0.5f, chromaY * 0.5f, inputSize / 2);
        }
    }
}
