#include <catch2/catch_all.hpp>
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

TEST_CASE("ImageManip adds bars at the sides of a picture that has the height of the output", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig config;
    config.setOutputSize(64, 48, ImageManipConfig::ResizeMode::LETTERBOX);
    for(const uint32_t left : {16U, 0U}) {
        CAPTURE(left);
        config.base.setOutputCenter(left != 0);
        const auto output = run(manip, config, makePacked(ImgFrame::Type::RGB888i, 32, 48));
        REQUIRE(output);
        const PixelFn expected = [left](uint32_t x, uint32_t y, uint32_t c) { return x < left || x >= left + 32 ? uint8_t(0) : pattern(x - left, y, c); };
        CHECK(countMismatches(*output, 64, 48, 3, expected) == 0);
    }
}

TEST_CASE("ImageManip moves a picture by half a pixel to the side", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig config;
    config.addCrop(dai::Rect(0.5F, 0, 64, 48, false));
    const auto output = run(manip, config, makePacked(ImgFrame::Type::RGB888i, 64, 48));
    REQUIRE(output);
    CHECK(countMismatches(*output, 63, 48, 3, [](uint32_t x, uint32_t y, uint32_t c) { return (pattern(x, y, c) + pattern(x + 1, y, c) + 1) / 2; }) == 0);
}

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
