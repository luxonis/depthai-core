#include "../../../helpers/law_test.hpp"
#include "depthai/utility/ColorizeDepthFrame.hpp"

namespace {

using Type = dai::ImgFrame::Type;
using Bytes = std::vector<uint8_t>;

static constexpr double FLOAT_ROUNDING_IN_COLOR_STEPS = 0.001;

dai::ImgFrame movedAndPadded(const cv::Mat& depth, Type type, unsigned firstOffset) {
    dai::ImgFrame frame;
    frame.setCvFrame(depth, type);
    frame.setSequenceNum(7);
    const Bytes packed(frame.getData().begin(), frame.getData().end());
    const size_t row = frame.getStride(), stride = row + 8;
    Bytes padded(firstOffset + stride * depth.rows, 0x33);
    for(int y = 0; y < depth.rows; ++y) std::copy_n(&packed[y * row], row, &padded[firstOffset + y * stride]);
    frame.setStride(static_cast<unsigned>(stride)).setData(padded);
    frame.fb.p1Offset = firstOffset;
    return frame;
}

}  // namespace

TEST_CASE("each valid depth gets the color of its place in the range, and each invalid depth is black") {
    const unsigned seed = seeds(40);
    Rand r(seed);
    const auto type = std::array<Type, 4>{Type::RAW16, Type::GRAY8, Type::GRAYF16, Type::RAW32}[seed % 4];
    const bool useLog = seed / 4 % 2 == 1, autoRange = seed / 8 % 2 == 1;
    const auto map = r.integer(0, 1) ? cv::COLORMAP_JET : cv::COLORMAP_TURBO;
    const unsigned firstOffset = 4 * (seed % 5);
    CAPTURE(static_cast<int>(type), useLog, autoRange, static_cast<int>(map), firstOffset);
    const int maxValue = type == Type::GRAY8 ? 255 : 60000;
    float lo = static_cast<float>(r.integer(1, maxValue / 4));
    float hi = 2 * lo + static_cast<float>(r.integer(20, maxValue / 2));
    cv::Mat z(17, 33, CV_32FC1);
    for(auto& v : cv::Mat_<float>(z)) {
        const bool invalid = r.integer(0, 9) == 0, anywhere = r.integer(0, 1);
        v = invalid ? 0.f : static_cast<float>(anywhere ? r.integer(1, maxValue) : r.integer(static_cast<int>(lo), static_cast<int>(hi)));
    }
    z.at<float>(0, 0) = static_cast<float>(maxValue);
    if(type == Type::GRAYF16) {
        z.at<float>(0, 1) = NAN;
        z.at<float>(0, 2) = INFINITY;
        z.at<float>(0, 3) = -5;
        cv::Mat half;
        z.convertTo(half, CV_16F);
        half.convertTo(z, CV_32F);
    }
    const auto valid = [](float v) { return v > 0 && std::isfinite(v); };
    if(autoRange) {
        std::vector<float> values;
        std::copy_if(z.begin<float>(), z.end<float>(), std::back_inserter(values), valid);
        std::sort(values.begin(), values.end());
        lo = values[std::lround(0.03 * (values.size() - 1))];
        hi = values[std::lround(0.95 * (values.size() - 1))];
    }
    cv::Mat ramp(1, 256, CV_8UC1), colors;
    for(int i = 0; i < 256; ++i) ramp.at<uint8_t>(i) = static_cast<uint8_t>(i);
    cv::applyColorMap(ramp, colors, map);

    auto frame = movedAndPadded(z, type, firstOffset);
    const Bytes before(frame.getData().begin(), frame.getData().end());
    const float minNotBelowMax = static_cast<float>(r.integer(0, 9));
    auto out = dai::utility::colorizeDepthFrame(frame, autoRange ? minNotBelowMax : lo, autoRange ? 0 : hi, map, useLog);
    CHECK(Bytes(frame.getData().begin(), frame.getData().end()) == before);
    CHECK(out.getType() == Type::BGR888i);
    CHECK(out.getSequenceNum() == 7);
    const cv::Mat c = out.getCvFrame();
    REQUIRE(c.size() == z.size());
    CHECK(maxAbs(dai::utility::colorizeDepthFrame(z, autoRange ? minNotBelowMax : lo, autoRange ? 0 : hi, map, useLog), c) == 0);
    int inside = 0, black = 0;
    for(int y = 0; y < z.rows; ++y) {
        for(int x = 0; x < z.cols; ++x) {
            const float v = z.at<float>(y, x);
            const auto& got = c.at<cv::Vec3b>(y, x);
            if(!valid(v)) {
                CHECK(got == cv::Vec3b(0, 0, 0));
                ++black;
                continue;
            }
            const double depth = static_cast<double>(v), low = static_cast<double>(lo), high = static_cast<double>(hi);
            const double share = useLog ? std::log(depth / low) / std::log(high / low) : (depth - low) / (high - low);
            const double place = 255 * std::clamp(share, 0., 1.);
            const auto below = colors.at<cv::Vec3b>(static_cast<int>(std::lround(std::max(0., place - FLOAT_ROUNDING_IN_COLOR_STEPS))));
            const auto above = colors.at<cv::Vec3b>(static_cast<int>(std::lround(std::min(255., place + FLOAT_ROUNDING_IN_COLOR_STEPS))));
            if(got != below && got != above) FAIL_CHECK("depth " << v << ", place " << place << " in " << lo << ".." << hi << ", color " << got);
            inside += place > 1 && place < 254;
        }
    }
    CHECK(inside > 50);
    CHECK(black > 10);
}

TEST_CASE("an image without a depth value, or with an unknown colormap, becomes a black image of the same size") {
    using dai::utility::colorizeDepthFrame;
    const cv::Mat black(3, 5, CV_8UC3, cv::Scalar());
    CHECK(colorizeDepthFrame(cv::Mat(), 1, 100).empty());
    CHECK(maxAbs(colorizeDepthFrame(cv::Mat(3, 5, CV_16UC1, cv::Scalar(0)), 0, 0), black) == 0);
    CHECK(maxAbs(colorizeDepthFrame(cv::Mat(3, 5, CV_8UC3, cv::Scalar::all(50)), 1, 100), black) == 0);
    CHECK(maxAbs(colorizeDepthFrame(*frameOf(cv::Mat(3, 5, CV_8UC3, cv::Scalar::all(50)), Type::BGR888i), 1, 100).getCvFrame(), black) == 0);
    CHECK(maxAbs(colorizeDepthFrame(cv::Mat(3, 5, CV_16UC1, cv::Scalar(50)), 1, 100, cv::ColormapTypes(31)), black) == 0);
    dai::ImgFrame noData;
    noData.setType(Type::RAW16).setSize(5, 3);
    CHECK(maxAbs(colorizeDepthFrame(noData).getCvFrame(), black) == 0);
}
