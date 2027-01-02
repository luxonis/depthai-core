#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <opencv2/core.hpp>
#include <optional>
#include <vector>

#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/ImageManipImpl.hpp"

using dai::ImageManipConfig;
using dai::ImgFrame;
using namespace dai::impl;

namespace {

using Manip = ImageManipOperations<ImageManipMemory, ColorChangeH, WarpH>;
using PixelFn = std::function<uint8_t(uint32_t x, uint32_t y, uint32_t c)>;

uint32_t packedChannels(ImgFrame::Type type) {
    return type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i ? 3 : 1;
}

struct Image {
    ImgFrame::Type type;
    FrameSpecs specs;
    std::shared_ptr<ImageManipMemory> data;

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
    Image img{type, FrameSpecs{width, height, padding, 0, 0, stride, 0, 0}, std::make_shared<ImageManipMemory>(padding + stride * height)};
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
    auto out = std::make_shared<ImageManipMemory>(outputSize);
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

TEST_CASE("ImageManip undistorts a rotated crop after a full-size undistort", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::RGB888i, 64, 48);
    const std::vector<float> distortion{-0.2F, 0.05F, 0, 0};
    const std::array<std::array<float, 3>, 3> intrinsics{{{50, 0, 32}, {0, 50, 24}, {0, 0, 1}}};
    const auto flatten = [](const std::array<std::array<float, 3>, 3>& m) {
        return std::array<float, 9>{m[0][0], m[0][1], m[0][2], m[1][0], m[1][1], m[1][2], m[2][0], m[2][1], m[2][2]};
    };
    const auto undistort = [&](Manip& manip, const ImageManipConfig& cfg, const std::vector<float>& coefficients) {
        manip.build(cfg.base, cfg.outputFrameType, input.specs, input.type);
        manip.buildUndistort(true,
                             flatten(intrinsics),
                             flatten(matmul(manip.getMatrix(), intrinsics)),
                             coefficients,
                             std::nullopt,
                             input.type,
                             input.specs.width,
                             input.specs.height,
                             manip.getOutputWidth(),
                             manip.getOutputHeight());
        CHECK(manip.undistortEnabled() == !coefficients.empty());
        auto out = std::make_shared<ImageManipMemory>(manip.getOutputSize());
        if(!coefficients.empty()) REQUIRE(manip.apply(input.data, out));
        return Image{input.type, manip.getOutputFrameSpecs(input.type), out};
    };
    const auto checkSame = [](const Image& actual, const Image& expected) {
        REQUIRE(actual.specs.width == expected.specs.width);
        REQUIRE(actual.specs.height == expected.specs.height);
        CHECK(countMismatches(actual, expected.specs.width, expected.specs.height, 3, [&](uint32_t x, uint32_t y, uint32_t c) { return expected.at(x, y, c); })
              == 0);
    };

    ImageManipConfig fullSize;
    fullSize.setUndistort(true);
    ImageManipConfig rotatedCrop;
    rotatedCrop.addRotateDeg(7).addCrop(8, 4, 32, 24).setUndistort(true);

    Manip freshFullSize({}), freshRotatedCrop({}), reused({});
    const auto expectedFullSize = undistort(freshFullSize, fullSize, distortion);
    const auto expectedRotatedCrop = undistort(freshRotatedCrop, rotatedCrop, distortion);
    CHECK(countMismatches(expectedFullSize, 64, 48, 3, pattern) > 0);

    for(int round = 0; round < 2; ++round) {
        CAPTURE(round);
        checkSame(undistort(reused, fullSize, distortion), expectedFullSize);
        checkSame(undistort(reused, rotatedCrop, distortion), expectedRotatedCrop);
        checkSame(undistort(reused, rotatedCrop, distortion), expectedRotatedCrop);
    }
    undistort(reused, fullSize, {});
    checkSame(undistort(reused, rotatedCrop, distortion), expectedRotatedCrop);
}

TEST_CASE("ImageManip resets the operations of the previous configuration", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::RGB888i, 64, 48);
    Manip manip({});

    ImageManipConfig convert;
    convert.setFrameType(ImgFrame::Type::BGR888i);
    ImageManipConfig crop;
    crop.addCrop(8, 4, 32, 24);
    ImageManipConfig cancelled;
    cancelled.addFlipHorizontal().addFlipHorizontal();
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

        const auto copied = run(manip, cancelled, input);
        REQUIRE(copied);
        CHECK(countMismatches(*copied, 64, 48, 3, pattern) == 0);

        run(manip, passthrough, input);
        CHECK(manip.getOutputSize() == 0);
        CHECK(manip.getOutputWidth() == 64);
        CHECK(manip.getOutputHeight() == 48);
        CHECK(manip.getOutputFrameType() == ImgFrame::Type::RGB888i);
    }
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

TEST_CASE("ImageManip keeps every pixel of a crop given in fractions of the picture", "[ImageManip]") {
    Manip manip({});
    for(uint32_t width = 2; width <= 160; ++width) {
        for(const uint32_t height : {2U, 30U, 45U, 101U}) {
            CAPTURE(width, height);
            const auto input = makePacked(ImgFrame::Type::GRAY8, width, height);
            ImageManipConfig whole;
            whole.addCrop(dai::Rect(0, 0, 1, 1), true);
            ImageManipConfig rotated;
            rotated.addCropRotatedRect(dai::RotatedRect(dai::Point2f(0.5F, 0.5F, true), dai::Size2f(1, 1, true), 0), true);
            ImageManipConfig quarter;
            quarter.addCrop(dai::Rect(0.5F, 0.5F, 0.5F, 0.5F), true);
            for(const auto& config : {whole, rotated}) {
                const auto output = run(manip, config, input);
                REQUIRE(output);
                REQUIRE(output->specs.width == width);
                REQUIRE(output->specs.height == height);
                CHECK(countMismatches(*output, width, height, 1, pattern) == 0);
            }
            if(width % 2 == 0 && height % 2 == 0) {
                const auto output = run(manip, quarter, input);
                REQUIRE(output);
                CHECK(output->specs.width == width / 2);
                CHECK(output->specs.height == height / 2);
            }
        }
    }
}

TEST_CASE("The colors of a YUV420p output are right in getCvFrame and in a second ImageManip", "[ImageManip]") {
    const auto [width, height] = GENERATE(std::array<uint32_t, 2>{640, 480}, std::array<uint32_t, 2>{300, 200}, std::array<uint32_t, 2>{640, 320});
    CAPTURE(width, height);
    const cv::Mat bgr(static_cast<int>(height), static_cast<int>(width), CV_8UC3, cv::Scalar(90, 40, 200));
    auto input = makePacked(ImgFrame::Type::BGR888i, width, height);
    std::copy(bgr.datastart, bgr.dataend, input.bytes());

    Manip toYuv({}), toBgr({});
    ImageManipConfig yuvConfig, bgrConfig;
    yuvConfig.setFrameType(ImgFrame::Type::YUV420p);
    bgrConfig.setFrameType(ImgFrame::Type::BGR888i);
    const auto yuv = run(toYuv, yuvConfig, input);
    REQUIRE(yuv);
    ImgFrame frame;
    frame.setType(ImgFrame::Type::YUV420p).setSize(width, height).setStride(yuv->specs.p1Stride);
    frame.fb.p1Offset = yuv->specs.p1Offset;
    frame.fb.p2Offset = yuv->specs.p2Offset;
    frame.fb.p3Offset = yuv->specs.p3Offset;
    frame.data = yuv->data;
    CHECK(cv::norm(frame.getCvFrame(), bgr, cv::NORM_INF) <= 3);

    const auto output = run(toBgr, bgrConfig, {ImgFrame::Type::YUV420p, getSrcFrameSpecs(frame.fb), yuv->data});
    REQUIRE(output);
    CHECK(cv::norm(cv::Mat(bgr.size(), CV_8UC3, output->bytes(), output->specs.p1Stride), bgr, cv::NORM_INF) <= 3);
}

TEST_CASE("ImageManip keeps a strip of one pixel at each side of a YUV420 frame", "[ImageManip]") {
    const auto type = GENERATE(ImgFrame::Type::NV12, ImgFrame::Type::YUV420p);
    const auto crop = GENERATE(dai::Rect(63, 0, 32, 48), dai::Rect(0, 47, 64, 32), dai::Rect(-31, 0, 32, 48), dai::Rect(0, -31, 64, 32));
    const bool resize = GENERATE(false, true);
    CAPTURE(type, crop.x, crop.y, resize);
    ImgFrame frame;
    frame.setCvFrame(cv::Mat(48, 64, CV_8UC3, cv::Scalar::all(200)), type);
    const auto pixels = frame.getData();
    const auto data = std::make_shared<ImageManipMemory>(pixels.size());
    std::copy(pixels.begin(), pixels.end(), data->getOffsetData().begin());

    Manip manip({});
    ImageManipConfig config;
    config.addCrop(crop, false);
    if(resize) config.setOutputSize(80, 80, ImageManipConfig::ResizeMode::STRETCH);
    const auto output = run(manip, config, {type, getSrcFrameSpecs(frame.fb), data});
    REQUIRE(output);
    CHECK(countMismatches(*output, output->specs.width, output->specs.height, 1, [](uint32_t, uint32_t, uint32_t) { return uint8_t(0); }) > 0);
}

TEST_CASE("ImageManip resizes NV12 and YUV420p frames of odd size", "[ImageManip]") {
    const auto type = GENERATE(ImgFrame::Type::NV12, ImgFrame::Type::YUV420p);
    CAPTURE(type);
    constexpr uint32_t chroma = 641 * 401;
    const FrameSpecs specs = type == ImgFrame::Type::NV12 ? FrameSpecs{641, 401, 0, chroma, chroma, 641, 641, 641}
                                                          : FrameSpecs{641, 401, 0, chroma, chroma + 320 * 200, 641, 320, 320};
    const auto data = std::make_shared<ImageManipMemory>(getFrameSize(type, specs));
    std::fill(data->getOffsetData().begin(), data->getOffsetData().end(), static_cast<uint8_t>(90));
    Manip manip({});
    ImageManipConfig config;
    config.setOutputSize(320, 200, ImageManipConfig::ResizeMode::STRETCH);
    const auto output = run(manip, config, {type, specs, data});
    REQUIRE(output);
    CHECK(countMismatches(*output, 320, 200, 1, [](uint32_t, uint32_t, uint32_t) { return static_cast<uint8_t>(90); }) == 0);
    const auto* chromaRow = output->bytes() + output->specs.p2Offset + size_t{99} * output->specs.p2Stride;
    CHECK(std::count(chromaRow, chromaRow + 160, static_cast<uint8_t>(90)) == 160);
}

TEST_CASE("ImageManip rotates by right angles and flips as exact copies of all planes", "[ImageManip]") {
    struct Op {
        std::function<void(ImageManipConfig&)> add;
        std::array<int, 4> source;  // Source x = s0 x + s1 y, source y = s2 x + s3 y, mirrored into the plane
    };
    const std::vector<Op> ops{{[](ImageManipConfig& c) { c.addRotateDeg(90); }, {0, 1, -1, 0}},
                              {[](ImageManipConfig& c) { c.addRotateDeg(180); }, {-1, 0, 0, -1}},
                              {[](ImageManipConfig& c) { c.addRotateDeg(270); }, {0, -1, 1, 0}},
                              {[](ImageManipConfig& c) { c.addFlipHorizontal(); }, {-1, 0, 0, 1}},
                              {[](ImageManipConfig& c) { c.addFlipVertical(); }, {1, 0, 0, -1}}};
    const auto type = GENERATE(ImgFrame::Type::GRAY8, ImgFrame::Type::NV12);
    const uint32_t width = 64;
    const uint32_t height = type == ImgFrame::Type::NV12 ? 48 : 49;
    Image input{type, FrameSpecs{width, height, 0, width * height, 0, width, width, 0}, std::make_shared<ImageManipMemory>(width * height * 3 / 2)};
    for(uint32_t i = 0; i < width * height * 3 / 2; ++i) input.bytes()[i] = pattern(i % width, i / width, 0);
    for(size_t index = 0; index < ops.size(); ++index) {
        CAPTURE(type, index);
        const auto& s = ops[index].source;
        Manip manip({});
        ImageManipConfig config;
        ops[index].add(config);
        const auto output = run(manip, config, input);
        REQUIRE(output);
        REQUIRE(output->specs.width == (s[0] == 0 ? height : width));
        REQUIRE(output->specs.height == (s[0] == 0 ? width : height));
        for(int plane = 0; plane < (type == ImgFrame::Type::NV12 ? 2 : 1); ++plane) {
            const int w = static_cast<int>(width) >> plane;
            const int h = static_cast<int>(height) >> plane;
            const int channels = plane + 1;
            const auto at = [&](const Image& image, int x, int y, int c) {
                const auto& specs = image.specs;
                return image.bytes()[(plane == 0 ? specs.p1Offset : specs.p2Offset) + y * (plane == 0 ? specs.p1Stride : specs.p2Stride) + x * channels + c];
            };
            size_t mismatches = 0;
            for(int y = 0; y < (s[0] == 0 ? w : h); ++y) {
                for(int x = 0; x < (s[0] == 0 ? h : w); ++x) {
                    const int sx = s[0] * x + s[1] * y + (s[0] + s[1] < 0 ? w - 1 : 0);
                    const int sy = s[2] * x + s[3] * y + (s[2] + s[3] < 0 ? h - 1 : 0);
                    for(int c = 0; c < channels; ++c) mismatches += at(*output, x, y, c) != at(input, sx, sy, c);
                }
            }
            CHECK(mismatches == 0);
        }
    }
}

TEST_CASE("ImageManip on the host samples a resized picture at the centers of its pixels", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::GRAY8, 64, 48);
    Manip manip({});
    ImageManipConfig config;
    config.setOutputSize(32, 24, ImageManipConfig::ResizeMode::STRETCH);
    const auto output = run(manip, config, input);
    REQUIRE(output);
    size_t far = 0;
    for(uint32_t y = 0; y < 24; ++y) {
        for(uint32_t x = 0; x < 32; ++x) {
            const int mean = (input.at(2 * x, 2 * y) + input.at(2 * x + 1, 2 * y) + input.at(2 * x, 2 * y + 1) + input.at(2 * x + 1, 2 * y + 1) + 2) / 4;
            far += std::abs(output->at(x, y) - mean) > 1;
        }
    }
    CHECK(far == 0);
}

TEST_CASE("The color of an NV12 picture stays with its brightness in an odd crop and a four-point warp", "[ImageManip]") {
    constexpr uint32_t size = 96;
    constexpr uint32_t outSize = 64;
    Image input{ImgFrame::Type::NV12, FrameSpecs{size, size, 0, size * size, 0, size, size, 0}, std::make_shared<ImageManipMemory>(size * size * 3 / 2)};
    for(uint32_t y = 0; y < size * 3 / 2; ++y) {
        for(uint32_t x = 0; x < size; ++x) input.bytes()[y * size + x] = static_cast<uint8_t>(y < size ? x + y + 20 : 2 * (x / 2 + y - size) + 21);
    }
    ImageManipConfig config;
    if(GENERATE(true, false))
        config.addCrop(3, 3, outSize, outSize);
    else
        config.addTransformFourPoints({dai::Point2f(20, 10), dai::Point2f(80, 24), dai::Point2f(70, 84), dai::Point2f(12, 60)},
                                      {dai::Point2f(0, 0), dai::Point2f(outSize, 0), dai::Point2f(outSize, outSize), dai::Point2f(0, outSize)});
    config.setOutputSize(outSize, outSize);
    Manip manip({});
    const auto output = run(manip, config, input);
    REQUIRE(output);
    REQUIRE(output->specs.width == outSize);
    float worst = 0;
    for(uint32_t y = 1; y < outSize / 2 - 1; ++y) {
        for(uint32_t x = 1; x < outSize / 2 - 1; ++x) {
            const float brightness =
                (output->at(2 * x, 2 * y) + output->at(2 * x + 1, 2 * y) + output->at(2 * x, 2 * y + 1) + output->at(2 * x + 1, 2 * y + 1)) / 4.f;
            worst = std::max(worst, std::abs(output->bytes()[output->specs.p2Offset + y * output->specs.p2Stride + 2 * x] - brightness));
        }
    }
    CHECK(worst < 1.5f);
}

TEST_CASE("ImageManip rotations by 90, 180 and 270 degrees have exact matrices", "[ImageManip]") {
    const auto input = makePacked(ImgFrame::Type::GRAY8, 64, 48);
    for(const float degrees : {90.f, 180.f, 270.f}) {
        Manip manip({});
        ImageManipConfig config;
        config.addRotateDeg(degrees);
        REQUIRE(run(manip, config, input));
        const auto m = manip.getMatrix();
        for(const float v : {m[0][0], m[0][1], m[1][0], m[1][1]}) CHECK((v == 0.f || std::fabs(v) == 1.f));
    }
}

TEST_CASE("The frame specs of a one-plane output have no second and third plane", "[ImageManip]") {
    Manip manip({});
    for(const auto type : {ImgFrame::Type::GRAY8, ImgFrame::Type::RAW8}) {
        CAPTURE(type);
        ImageManipConfig planar;
        planar.setOutputSize(40, 30).setFrameType(ImgFrame::Type::RGB888p);
        ImageManipConfig onePlane;
        onePlane.setOutputSize(40, 30);
        REQUIRE(run(manip, planar, makePacked(type, 64, 48)));
        const auto output = run(manip, onePlane, makePacked(type, 64, 48));
        REQUIRE(output);
        CHECK(output->specs.p2Offset == 0);
        CHECK(output->specs.p3Offset == 0);
        CHECK(output->specs.p2Stride == 0);
        CHECK(output->specs.p3Stride == 0);
    }
}

TEST_CASE("ImageManip copies every pixel of a crop larger than 4000x3000", "[ImageManip]") {
    Manip manip({});
    ImageManipConfig config;
    config.addCrop(100, 200, 4200, 3200);
    const auto output = run(manip, config, makePacked(ImgFrame::Type::GRAY8, 4400, 3500));
    REQUIRE(output);
    REQUIRE(output->specs.width == 4200);
    REQUIRE(output->specs.height == 3200);
    CHECK(countMismatches(*output, 4200, 3200, 1, [](uint32_t x, uint32_t y, uint32_t c) { return pattern(x + 100, y + 200, c); }) == 0);
}

TEST_CASE("ImageManip only clamps automatic output size for unbounded perspective transforms", "[ImageManip]") {
    const auto outputSize = [](ImageManipConfig config, size_t width, size_t height) {
        std::vector<dai::ManipOp> outputOps;
        getFullTransform<std::vector<dai::ManipOp>>(config.base, width, height, ImgFrame::Type::GRAY8, ImgFrame::Type::GRAY8, outputOps);
        return std::pair<uint32_t, uint32_t>{config.base.outputWidth, config.base.outputHeight};
    };

    CHECK(outputSize(ImageManipConfig().addCrop(0, 0, 5000, 4000).addScale(2.0f, 2.0f), 8000, 6000) == std::pair<uint32_t, uint32_t>{10000, 8000});
    CHECK(outputSize(ImageManipConfig().addCrop(100, 200, 5000, 4000).setOutputCenter(false), 8000, 6000) == std::pair<uint32_t, uint32_t>{5000, 4000});
    CHECK(outputSize(ImageManipConfig().addFlipHorizontal(), 8000, 6000) == std::pair<uint32_t, uint32_t>{8000, 6000});
    CHECK(outputSize(ImageManipConfig().addRotateDeg(90), 4000, 3000) == std::pair<uint32_t, uint32_t>{3000, 4000});
    CHECK(outputSize(ImageManipConfig().addTransformPerspective({1, 0, 0, 0, 1, 0, -0.000124f, 0, 1}), 8000, 6000)
          == std::pair<uint32_t, uint32_t>{4000, 3000});
    CHECK(outputSize(ImageManipConfig().addTransformPerspective({1, 0, 0, 0, 1, 0, 0.00001f, 0, 1}).addCrop(0, 0, 5000, 4000), 8000, 6000)
          == std::pair<uint32_t, uint32_t>{5000, 4000});
}
