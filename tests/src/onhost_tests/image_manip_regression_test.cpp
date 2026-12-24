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

Image makePacked(ImgFrame::Type type, uint32_t width, uint32_t height, uint32_t padding = 0) {
    const uint32_t channels = packedChannels(type);
    const uint32_t stride = width * channels + padding;
    Image img{type, FrameSpecs{width, height, padding, 0, 0, stride, 0, 0}, std::make_shared<_ImageManipMemory>(padding + stride * height)};
    for(uint32_t y = 0; y < height; ++y) {
        for(uint32_t x = 0; x < width; ++x) {
            for(uint32_t c = 0; c < channels; ++c) img.bytes()[padding + y * stride + x * channels + c] = pattern(x, y, c);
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

TEST_CASE("ImageManip writes the output when its operations cancel each other out", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::RGB888i, 64, 48);
    Manip manip({});
    ImageManipConfig config;
    config.addFlipHorizontal().addFlipHorizontal();
    const auto output = run(manip, config, input);
    REQUIRE(output);
    CHECK(countMismatches(*output, 64, 48, 3, pattern) == 0);
}

TEST_CASE("ImageManip follows a new layout of the input frames", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig crop;
    crop.addCrop(8, 4, 32, 24);
    for(const uint32_t padding : {0U, 12U, 40U, 0U}) {
        CAPTURE(padding);
        const auto output = run(manip, crop, makePacked(ImgFrame::Type::RGB888i, 64, 48, padding));
        REQUIRE(output);
        CHECK(countMismatches(*output, 32, 24, 3, [](uint32_t x, uint32_t y, uint32_t c) { return pattern(x + 8, y + 4, c); }) == 0);
    }
}

TEST_CASE("ImageManip adds bars at the sides of a picture that has the height of the output", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig config;
    config.setOutputSize(64, 48, ImageManipConfig::ResizeMode::LETTERBOX);
    const auto output = run(manip, config, makePacked(ImgFrame::Type::RGB888i, 32, 48));
    REQUIRE(output);
    CHECK(countMismatches(*output, 64, 48, 3, [](uint32_t x, uint32_t y, uint32_t c) { return x < 16 || x >= 48 ? uint8_t(0) : pattern(x - 16, y, c); }) == 0);
}

TEST_CASE("ImageManip crops the last quarter of a picture with odd sizes", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig config;
    config.addCrop(32, 24, 32, 24);
    const auto output = run(manip, config, makePacked(ImgFrame::Type::RGB888i, 65, 49));
    REQUIRE(output);
    CHECK(countMismatches(*output, 32, 24, 3, [](uint32_t x, uint32_t y, uint32_t c) { return pattern(x + 32, y + 24, c); }) == 0);
}
