#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/ImageManipImpl.hpp"

using dai::ImageManipConfig;
using dai::ImgFrame;
using namespace dai::impl;

namespace {

using Manip = ImageManipOperations<_ImageManipMemory, ColorChangeH, WarpH>;
using PixelFn = std::function<uint8_t(uint32_t x, uint32_t y, uint32_t c)>;

uint32_t packedChannels(ImgFrame::Type type) {
    return type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i ? 3 : 1;
}

struct Image {
    ImgFrame::Type type;
    FrameSpecs specs;
    std::shared_ptr<_ImageManipMemory> data;

    uint8_t* bytes() const {
        return data->getOffsetData().data();
    }
    uint8_t at(uint32_t x, uint32_t y, uint32_t c = 0) const {
        return bytes()[specs.p1Offset + y * specs.p1Stride + x * packedChannels(type) + c];
    }
};

uint8_t pattern(uint32_t x, uint32_t y, uint32_t c) {
    return static_cast<uint8_t>((x * 7 + y * 13 + c * 61 + (x * y) % 17) & 0xFF);
}

Image makePacked(ImgFrame::Type type, uint32_t width, uint32_t height) {
    const uint32_t channels = packedChannels(type);
    const uint32_t stride = width * channels;
    Image img{type, FrameSpecs{width, height, 0, 0, 0, stride, 0, 0}, std::make_shared<_ImageManipMemory>(stride * height)};
    for(uint32_t y = 0; y < height; ++y) {
        for(uint32_t x = 0; x < width; ++x) {
            for(uint32_t c = 0; c < channels; ++c) img.bytes()[y * stride + x * channels + c] = pattern(x, y, c);
        }
    }
    return img;
}

std::optional<Image> run(Manip& manip, const ImageManipConfig& cfg, const Image& in) {
    manip.build(cfg.base, cfg.outputFrameType, in.specs, in.type);
    const size_t outputSize = manip.getOutputSize();
    if(outputSize == 0) return in;
    auto out = std::make_shared<_ImageManipMemory>(outputSize);
    if(!manip.apply(in.data, out)) return std::nullopt;
    const auto type = manip.getOutputFrameType();
    return Image{type, manip.getOutputFrameSpecs(type), out};
}

size_t countMismatches(const Image& out, uint32_t width, uint32_t height, uint32_t channels, const PixelFn& expected) {
    size_t mismatches = 0;
    for(uint32_t y = 0; y < height; ++y) {
        for(uint32_t x = 0; x < width; ++x) {
            for(uint32_t c = 0; c < channels; ++c) mismatches += out.at(x, y, c) != expected(x, y, c);
        }
    }
    return mismatches;
}

}  // namespace

TEST_CASE("ImageManip resets the operations of the previous configuration", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::RGB888i, 64, 48);
    Manip manip({});

    ImageManipConfig convert;
    convert.setFrameType(ImgFrame::Type::BGR888i);
    ImageManipConfig crop;
    crop.addCrop(8, 4, 32, 24);
    ImageManipConfig passthrough;

    for(int round = 0; round < 2; ++round) {
        auto cropped = run(manip, crop, input);
        REQUIRE(cropped);
        REQUIRE(cropped->type == ImgFrame::Type::RGB888i);
        REQUIRE(cropped->specs.width == 32);
        REQUIRE(cropped->specs.height == 24);
        CHECK(countMismatches(*cropped, 32, 24, 3, [](uint32_t x, uint32_t y, uint32_t c) { return pattern(x + 8, y + 4, c); }) == 0);

        auto converted = run(manip, convert, input);
        REQUIRE(converted);
        REQUIRE(converted->type == ImgFrame::Type::BGR888i);
        REQUIRE(converted->specs.width == 64);
        REQUIRE(converted->specs.height == 48);
        CHECK(countMismatches(*converted, 64, 48, 3, [](uint32_t x, uint32_t y, uint32_t c) { return pattern(x, y, 2 - c); }) == 0);
        CHECK(manip.getSrcCrops().empty());
        CHECK(manip.getMatrix() == std::array<std::array<float, 3>, 3>{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}});

        run(manip, passthrough, input);
        CHECK(manip.getOutputSize() == 0);
        CHECK(manip.getOutputWidth() == 64);
        CHECK(manip.getOutputHeight() == 48);
        CHECK(manip.getOutputFrameType() == ImgFrame::Type::RGB888i);
    }
}

TEST_CASE("ImageManip undistorts a fisheye camera with the fisheye model", "[ImageManip]") {
    // A smooth scene seen through a fisheye lens (coefficients of a real ~180 deg lens, image scaled to 320x256). The fisheye
    // coefficients are k1..k4: the perspective model would read them as k1, k2, p1, p2 and leave the image distorted.
    constexpr uint32_t width = 320, height = 256;
    const std::array<float, 9> cameraMatrix = {120.f, 0.f, 154.f, 0.f, 120.f, 118.f, 0.f, 0.f, 1.f};
    std::vector<float> distCoeffs = {0.00874f, -0.01786f, 0.01867f, -0.00698f};
    distCoeffs.resize(14, 0.f);
    auto scene = [](double x, double y) { return 128.0 + 90.0 * std::sin(x / 9.0) * std::cos(y / 11.0); };

    cv::Mat K(3, 3, CV_32F, const_cast<float*>(cameraMatrix.data()));
    cv::Mat D(4, 1, CV_32F, distCoeffs.data());
    std::vector<cv::Point2f> distorted, ideal;
    for(uint32_t y = 0; y < height; ++y)
        for(uint32_t x = 0; x < width; ++x) distorted.emplace_back(static_cast<float>(x), static_cast<float>(y));
    cv::fisheye::undistortPoints(distorted, ideal, K, D, cv::noArray(), K);

    Image input{ImgFrame::Type::GRAY8, FrameSpecs{width, height, 0, 0, 0, width, 0, 0}, std::make_shared<_ImageManipMemory>(width * height)};
    for(size_t i = 0; i < ideal.size(); ++i) input.bytes()[i] = cv::saturate_cast<uint8_t>(scene(ideal[i].x, ideal[i].y));

    auto meanError = [&](dai::CameraModel model) {
        Manip manip({});
        ImageManipConfig cfg;
        cfg.setUndistort(true);
        manip.build(cfg.base, cfg.outputFrameType, input.specs, input.type);
        manip.buildUndistort(true, cameraMatrix, cameraMatrix, distCoeffs, std::nullopt, input.type, width, height, width, height, model);
        REQUIRE(manip.undistortEnabled());
        auto out = std::make_shared<_ImageManipMemory>(manip.getOutputSize());
        REQUIRE(manip.apply(input.data, out));
        const auto specs = manip.getOutputFrameSpecs(manip.getOutputFrameType());
        double sum = 0;
        size_t n = 0;
        for(uint32_t y = 48; y < height - 48; ++y) {  // the middle, where both models keep the whole image
            for(uint32_t x = 60; x < width - 60; ++x, ++n) {
                sum += std::abs(out->getOffsetData()[specs.p1Offset + y * specs.p1Stride + x] - std::clamp(scene(x, y), 0.0, 255.0));
            }
        }
        return sum / static_cast<double>(n);
    };

    const double fisheye = meanError(dai::CameraModel::Fisheye);
    const double perspective = meanError(dai::CameraModel::Perspective);
    CAPTURE(fisheye, perspective);
    REQUIRE(fisheye < 2.0);
    REQUIRE(perspective > 4.0 * fisheye);
}
