#include <algorithm>
#include <array>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "depthai/utility/ImageManipImpl.hpp"

using dai::ImgFrame;
using namespace dai::impl;

TEST_CASE("ImageManip converts full-range mono to RGB and BGR without touching padding", "[ImageManip][ColorConversion]") {
    const auto inputType = GENERATE(ImgFrame::Type::RAW8, ImgFrame::Type::GRAY8);
    const auto outputType = GENERATE(ImgFrame::Type::RGB888i, ImgFrame::Type::BGR888i, ImgFrame::Type::RGB888p, ImgFrame::Type::BGR888p);
    const bool packedSource = GENERATE(false, true);
    const bool packedDestination = GENERATE(false, true);
    const bool planar = outputType == ImgFrame::Type::RGB888p || outputType == ImgFrame::Type::BGR888p;
    // Odd width, row padding, separate plane strides/offsets, and memory-view offsets.
    const FrameSpecs srcSpecs{5, 2, 3, 0, 0, packedSource ? 5U : 8U, 0, 0};
    const FrameSpecs dstSpecs{5, 2, 5, 31, 59, packedDestination ? (planar ? 5U : 15U) : (planar ? 9U : 19U), 5, packedDestination ? 5U : 11U};
    constexpr size_t memoryOffset = 7;
    constexpr uint8_t sentinel = 0xA5;
    const size_t sourceSize = srcSpecs.p1Offset + (srcSpecs.height - 1) * srcSpecs.p1Stride + srcSpecs.width;
    auto src = std::make_shared<_ImageManipMemory>(memoryOffset + sourceSize);
    auto dst = std::make_shared<_ImageManipMemory>(100);
    std::fill(src->getData().begin(), src->getData().end(), sentinel);
    std::fill(dst->getData().begin(), dst->getData().end(), sentinel);
    src->setOffset(memoryOffset);
    dst->setOffset(memoryOffset);
    const std::array<uint8_t, 10> samples{0, 1, 16, 127, 255, 235, 254, 128, 64, 32};
    std::vector<uint8_t> expected(100, sentinel);
    const std::array<uint32_t, 3> offsets{dstSpecs.p1Offset, dstSpecs.p2Offset, dstSpecs.p3Offset};
    const std::array<uint32_t, 3> strides{dstSpecs.p1Stride, dstSpecs.p2Stride, dstSpecs.p3Stride};
    for(uint32_t y = 0; y < srcSpecs.height; ++y) {
        for(uint32_t x = 0; x < srcSpecs.width; ++x) {
            const uint8_t value = samples[y * srcSpecs.width + x];
            src->getOffsetData()[srcSpecs.p1Offset + y * srcSpecs.p1Stride + x] = value;
            for(size_t c = 0; c < 3; ++c) {
                const size_t pos = planar ? offsets[c] + y * strides[c] + x : dstSpecs.p1Offset + y * dstSpecs.p1Stride + 3 * x + c;
                expected[memoryOffset + pos] = value;
            }
        }
    }
    // Exercise the dispatcher used by ImageManip, including the RAW8/GRAY8 source type.
    ColorChangeH conversion;
    conversion.build(srcSpecs, dstSpecs, inputType, outputType);
    conversion.apply(src, dst);
    const auto result = dst->getData();
    REQUIRE(std::vector<uint8_t>(result.begin(), result.end()) == expected);
}

TEST_CASE("ImageManip rejects invalid mono source views before writing color output", "[ImageManip][ColorConversion]") {
    const auto inputType = GENERATE(ImgFrame::Type::RAW8, ImgFrame::Type::GRAY8);
    const auto outputType = GENERATE(ImgFrame::Type::RGB888i, ImgFrame::Type::BGR888i, ImgFrame::Type::RGB888p, ImgFrame::Type::BGR888p);
    FrameSpecs srcSpecs{5, 2, 3, 0, 0, 5, 0, 0};
    const FrameSpecs dstSpecs{5, 2, 0, 10, 20, outputType == ImgFrame::Type::RGB888p || outputType == ImgFrame::Type::BGR888p ? 5U : 15U, 5, 5};
    size_t viewSize = 10;
    SECTION("truncated pixel data") {
        // stride * height fits, but the plane offset puts the last three pixels outside the view.
    }
    SECTION("truncated padded row") {
        srcSpecs.p1Stride = 8;
        viewSize = 15;
    }
    SECTION("plane offset at the end") {
        srcSpecs.p1Offset = static_cast<uint32_t>(viewSize);
    }
    SECTION("plane offset beyond the end") {
        srcSpecs.p1Offset = std::numeric_limits<uint32_t>::max();
    }
    SECTION("stride smaller than width") {
        srcSpecs.p1Stride = 4;
        viewSize = 64;
    }
    SECTION("zero width and stride") {
        srcSpecs.width = 0;
        srcSpecs.p1Stride = 0;
    }
    SECTION("zero height") {
        srcSpecs.height = 0;
    }
    SECTION("row extent exceeds 32-bit arithmetic") {
        srcSpecs.width = 1;
        srcSpecs.height = 65537;
        srcSpecs.p1Stride = 65536;
    }
    constexpr size_t memoryOffset = 7;
    // Keep backing storage larger than the logical view so the pre-fix truncated-view
    // regression can fail without accessing memory outside the allocation.
    auto src = std::make_shared<_ImageManipMemory>(100);
    src->setSize(memoryOffset + viewSize);
    src->setOffset(memoryOffset);
    auto dst = std::make_shared<_ImageManipMemory>(30);
    constexpr uint8_t sentinel = 0xA5;
    std::fill(dst->getData().begin(), dst->getData().end(), sentinel);
    ColorChangeH conversion;
    conversion.build(srcSpecs, dstSpecs, inputType, outputType);
    REQUIRE_THROWS_AS(conversion.apply(src, dst), std::runtime_error);
    REQUIRE(std::all_of(dst->getData().begin(), dst->getData().end(), [sentinel](uint8_t value) { return value == sentinel; }));
}

namespace {

constexpr uint8_t guardByte = 0x5A;

struct GuardedOutput {
    std::vector<uint8_t> bytes;
    std::shared_ptr<_ImageManipMemory> memory;
    GuardedOutput(size_t size, size_t guard = 16)
        : bytes(size + guard, guardByte), memory(std::make_shared<_ImageManipMemory>(dai::span<uint8_t>(bytes.data(), size))) {}
    bool guardIntact(size_t size) const {
        return std::all_of(bytes.begin() + static_cast<std::ptrdiff_t>(size), bytes.end(), [](uint8_t value) { return value == guardByte; });
    }
};

std::shared_ptr<_ImageManipMemory> filledInput(size_t size, uint8_t first = 1) {
    auto memory = std::make_shared<_ImageManipMemory>(size);
    for(size_t i = 0; i < size; ++i) memory->getData()[i] = static_cast<uint8_t>(first + i);
    return memory;
}

void convert(const FrameSpecs& src,
             const FrameSpecs& dst,
             ImgFrame::Type from,
             ImgFrame::Type to,
             const std::shared_ptr<dai::OffsetMemory>& in,
             const std::shared_ptr<dai::OffsetMemory>& out) {
    ColorChangeH conversion;
    conversion.build(src, dst, from, to);
    conversion.apply(in, out);
}

}  // namespace

TEST_CASE("ImageManip rejects NV12 frame specs of height 0 without a stride and YUV420p below 2 rows", "[ImageManip]") {
    ImgFrame::Specs specs{};
    specs.width = 4;
    SECTION("NV12 of height 0") {
        specs.type = ImgFrame::Type::NV12;
    }
    SECTION("YUV420p of height 1") {
        specs.type = ImgFrame::Type::YUV420p;
        specs.height = 1;
        specs.stride = 4;
    }
    REQUIRE_THROWS_AS(getSrcFrameSpecs(specs), std::runtime_error);
}

TEST_CASE("ImageManip mono-to-color conversion rejects an output that is too small", "[ImageManip][ColorConversion]") {
    const bool planar = GENERATE(false, true);
    const FrameSpecs srcSpecs{5, 2, 0, 0, 0, 5, 0, 0};
    const FrameSpecs dstSpecs = planar ? FrameSpecs{5, 2, 0, 10, 20, 5, 5, 5} : FrameSpecs{5, 2, 0, 0, 0, 15, 15, 15};
    GuardedOutput out(29);
    REQUIRE_THROWS_AS(
        convert(srcSpecs, dstSpecs, ImgFrame::Type::GRAY8, planar ? ImgFrame::Type::RGB888p : ImgFrame::Type::RGB888i, filledInput(10), out.memory),
        std::runtime_error);
    REQUIRE(out.guardIntact(29));
}

TEST_CASE("ImageManip same-type conversion copies a padded input row by row into a tight output", "[ImageManip][ColorConversion]") {
    auto in = filledInput(40);
    GuardedOutput out(30);
    convert({5, 2, 0, 0, 0, 20, 20, 20}, {5, 2, 0, 0, 0, 15, 15, 15}, ImgFrame::Type::RGB888i, ImgFrame::Type::RGB888i, in, out.memory);
    std::vector<uint8_t> expected(in->getData().begin(), in->getData().begin() + 15);
    expected.insert(expected.end(), in->getData().begin() + 20, in->getData().begin() + 35);
    REQUIRE(std::vector<uint8_t>(out.bytes.begin(), out.bytes.begin() + 30) == expected);
    REQUIRE(out.guardIntact(30));
}

TEST_CASE("ImageManip RGB888p to BGR888p ignores the bytes after the third input plane", "[ImageManip][ColorConversion]") {
    const FrameSpecs specs{5, 2, 0, 10, 20, 5, 5, 5};
    auto in = filledInput(40);
    GuardedOutput out(30);
    convert(specs, specs, ImgFrame::Type::RGB888p, ImgFrame::Type::BGR888p, in, out.memory);
    std::vector<uint8_t> expected;
    for(const size_t plane : {20, 10, 0}) expected.insert(expected.end(), in->getData().begin() + plane, in->getData().begin() + plane + 10);
    REQUIRE(std::vector<uint8_t>(out.bytes.begin(), out.bytes.begin() + 30) == expected);
    REQUIRE(out.guardIntact(30));
}

TEST_CASE("ImageManip GRAY8 to NV12 rejects an output without room for the chroma", "[ImageManip][ColorConversion]") {
    GuardedOutput out(10);
    REQUIRE_THROWS_AS(convert({4, 2, 0, 0, 0, 4, 0, 0}, {4, 2, 0, 8, 8, 4, 4, 4}, ImgFrame::Type::GRAY8, ImgFrame::Type::NV12, filledInput(8), out.memory),
                      std::runtime_error);
    REQUIRE(out.guardIntact(10));
}

TEST_CASE("ImageManip RGB888i to YUV420p of an odd size writes chroma only inside its planes", "[ImageManip][ColorConversion]") {
    auto in = filledInput(27, 40);
    GuardedOutput odd(11);
    convert({3, 3, 0, 0, 0, 9, 9, 9}, {3, 3, 0, 9, 10, 3, 1, 1}, ImgFrame::Type::RGB888i, ImgFrame::Type::YUV420p, in, odd.memory);
    REQUIRE(odd.guardIntact(11));
    GuardedOutput even(6);
    convert({2, 2, 0, 0, 0, 9, 9, 9}, {2, 2, 0, 4, 5, 2, 1, 1}, ImgFrame::Type::RGB888i, ImgFrame::Type::YUV420p, in, even.memory);
    REQUIRE(odd.bytes[9] == even.bytes[4]);
    REQUIRE(odd.bytes[10] == even.bytes[5]);
}

TEST_CASE("ImageManip RGB888i to NV12 of an odd size writes chroma only inside its plane", "[ImageManip][ColorConversion]") {
    auto in = filledInput(27, 40);
    GuardedOutput odd(11);
    convert({3, 3, 0, 0, 0, 9, 9, 9}, {3, 3, 0, 9, 9, 3, 2, 2}, ImgFrame::Type::RGB888i, ImgFrame::Type::NV12, in, odd.memory);
    REQUIRE(odd.guardIntact(11));
    GuardedOutput even(6);
    convert({2, 2, 0, 0, 0, 9, 9, 9}, {2, 2, 0, 4, 4, 2, 2, 2}, ImgFrame::Type::RGB888i, ImgFrame::Type::NV12, in, even.memory);
    REQUIRE(odd.bytes[9] == even.bytes[4]);
    REQUIRE(odd.bytes[10] == even.bytes[5]);
}

TEST_CASE("ImageManip YUV420p to GRAY8 does not depend on the offset of the first plane", "[ImageManip][ColorConversion]") {
    constexpr uint32_t offset = 5;
    auto plain = filledInput(12, 60);
    auto shifted = std::make_shared<_ImageManipMemory>(offset + 12);
    std::copy(plain->getData().begin(), plain->getData().end(), shifted->getData().begin() + offset);
    GuardedOutput fromPlain(8);
    GuardedOutput fromShifted(8);
    convert({4, 2, 0, 8, 10, 4, 2, 2}, {4, 2, 0, 0, 0, 4, 0, 0}, ImgFrame::Type::YUV420p, ImgFrame::Type::GRAY8, plain, fromPlain.memory);
    convert({4, 2, offset, offset + 8, offset + 10, 4, 2, 2},
            {4, 2, 0, 0, 0, 4, 0, 0},
            ImgFrame::Type::YUV420p,
            ImgFrame::Type::GRAY8,
            shifted,
            fromShifted.memory);
    REQUIRE(fromShifted.bytes == fromPlain.bytes);
}

TEST_CASE("ImageManip YUV420p and NV12 of an odd size read chroma only inside their planes", "[ImageManip][ColorConversion]") {
    const auto from = GENERATE(ImgFrame::Type::YUV420p, ImgFrame::Type::NV12);
    const auto to = GENERATE(ImgFrame::Type::RGB888i, ImgFrame::Type::BGR888i, ImgFrame::Type::RGB888p, ImgFrame::Type::BGR888p, ImgFrame::Type::GRAY8);
    const bool planar = to == ImgFrame::Type::RGB888p || to == ImgFrame::Type::BGR888p;
    const uint32_t bytes = to == ImgFrame::Type::GRAY8 ? 9 : 27;
    auto in = std::make_shared<_ImageManipMemory>(32);
    std::fill(in->getData().begin(), in->getData().end(), 255);
    std::fill(in->getData().begin(), in->getData().begin() + 9, 100);
    in->getData()[9] = 128;
    in->getData()[10] = 128;
    GuardedOutput out(bytes);
    const FrameSpecs dst = planar ? FrameSpecs{3, 3, 0, 9, 18, 3, 3, 3} : FrameSpecs{3, 3, 0, 0, 0, bytes / 3, bytes / 3, bytes / 3};
    const FrameSpecs src = from == ImgFrame::Type::NV12 ? FrameSpecs{3, 3, 0, 9, 9, 3, 2, 2} : FrameSpecs{3, 3, 0, 9, 10, 3, 1, 1};
    convert(src, dst, from, to, in, out.memory);
    REQUIRE(std::all_of(out.bytes.begin(), out.bytes.begin() + bytes, [&](uint8_t v) { return v == out.bytes[0]; }));
    REQUIRE(out.guardIntact(bytes));
}

TEST_CASE("ImageManip odd-size conversion to aligned NV12 and YUV420p writes the edge chroma", "[ImageManip][ColorConversion]") {
    const auto to = GENERATE(ImgFrame::Type::NV12, ImgFrame::Type::YUV420p);
    constexpr uint32_t w = 5, h = 5;
    const FrameSpecs dstSpecs = getDstFrameSpecs(w, h, to);
    const size_t dstBytes = getAlignedOutputFrameSize(to, w, h);
    constexpr uint8_t sentinel = 0xA5;

    SECTION("RGB888i pure red writes edge chroma column and row") {
        const FrameSpecs srcSpecs = getDstFrameSpecs(w, h, ImgFrame::Type::RGB888i);
        auto in = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(ImgFrame::Type::RGB888i, w, h));
        for(uint32_t y = 0; y < h; ++y) {
            auto* row = in->getData().data() + srcSpecs.p1Offset + y * srcSpecs.p1Stride;
            for(uint32_t x = 0; x < w; ++x) {
                row[3 * x] = 255;
                row[3 * x + 1] = 0;
                row[3 * x + 2] = 0;
            }
        }
        auto out = std::make_shared<_ImageManipMemory>(dstBytes);
        std::fill(out->getData().begin(), out->getData().end(), sentinel);
        convert(srcSpecs, dstSpecs, ImgFrame::Type::RGB888i, to, in, out);
        const auto data = out->getData();
        if(to == ImgFrame::Type::NV12) {
            const uint8_t u0 = data[dstSpecs.p2Offset];
            const uint8_t v0 = data[dstSpecs.p2Offset + 1];
            REQUIRE(u0 != sentinel);
            REQUIRE(v0 != sentinel);
            for(uint32_t cy = 0; cy < (h + 1) / 2; ++cy) {
                for(uint32_t cx = 0; cx < (w + 1) / 2; ++cx) {
                    const size_t pos = dstSpecs.p2Offset + cy * dstSpecs.p2Stride + 2 * cx;
                    REQUIRE(data[pos] == u0);
                    REQUIRE(data[pos + 1] == v0);
                }
            }
        } else {
            const uint8_t u0 = data[dstSpecs.p2Offset];
            const uint8_t v0 = data[dstSpecs.p3Offset];
            REQUIRE(u0 != sentinel);
            REQUIRE(v0 != sentinel);
            for(uint32_t cy = 0; cy < (h + 1) / 2; ++cy) {
                for(uint32_t cx = 0; cx < (w + 1) / 2; ++cx) {
                    REQUIRE(data[dstSpecs.p2Offset + cy * dstSpecs.p2Stride + cx] == u0);
                    REQUIRE(data[dstSpecs.p3Offset + cy * dstSpecs.p3Stride + cx] == v0);
                }
            }
        }
    }

    if(to == ImgFrame::Type::NV12) {
        SECTION("GRAY8 to NV12 writes neutral chroma 128 in the edge column and row") {
            const FrameSpecs srcSpecs = getDstFrameSpecs(w, h, ImgFrame::Type::GRAY8);
            auto in = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(ImgFrame::Type::GRAY8, w, h));
            std::fill(in->getData().begin(), in->getData().end(), 90);
            auto out = std::make_shared<_ImageManipMemory>(dstBytes);
            std::fill(out->getData().begin(), out->getData().end(), sentinel);
            convert(srcSpecs, dstSpecs, ImgFrame::Type::GRAY8, ImgFrame::Type::NV12, in, out);
            const auto data = out->getData();
            for(uint32_t cy = 0; cy < (h + 1) / 2; ++cy) {
                for(uint32_t cx = 0; cx < (w + 1) / 2; ++cx) {
                    const size_t pos = dstSpecs.p2Offset + cy * dstSpecs.p2Stride + 2 * cx;
                    REQUIRE(data[pos] == 128);
                    REQUIRE(data[pos + 1] == 128);
                }
            }
        }
    }
}

TEST_CASE("ImageManip host color conversions produce known absolute pixel values", "[ImageManip][ColorConversion]") {
    constexpr uint32_t w = 4, h = 2;
    const auto makeSolid = [&](ImgFrame::Type type, uint8_t c0, uint8_t c1, uint8_t c2) {
        const FrameSpecs specs = getDstFrameSpecs(w, h, type);
        auto mem = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(type, w, h));
        auto data = mem->getData();
        if(type == ImgFrame::Type::RGB888i || type == ImgFrame::Type::BGR888i) {
            for(uint32_t y = 0; y < h; ++y)
                for(uint32_t x = 0; x < w; ++x) {
                    const size_t pos = specs.p1Offset + y * specs.p1Stride + 3 * x;
                    data[pos] = c0;
                    data[pos + 1] = c1;
                    data[pos + 2] = c2;
                }
        } else {
            for(uint32_t y = 0; y < h; ++y)
                for(uint32_t x = 0; x < w; ++x) {
                    data[specs.p1Offset + y * specs.p1Stride + x] = c0;
                    data[specs.p2Offset + y * specs.p2Stride + x] = c1;
                    data[specs.p3Offset + y * specs.p3Stride + x] = c2;
                }
        }
        return std::make_pair(specs, mem);
    };

    const FrameSpecs graySpecs = getDstFrameSpecs(w, h, ImgFrame::Type::GRAY8);
    const auto checkGray = [&](ImgFrame::Type from, uint8_t c0, uint8_t c1, uint8_t c2, uint8_t expected) {
        const auto [srcSpecs, in] = makeSolid(from, c0, c1, c2);
        auto out = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(ImgFrame::Type::GRAY8, w, h));
        convert(srcSpecs, graySpecs, from, ImgFrame::Type::GRAY8, in, out);
        REQUIRE(out->getData()[graySpecs.p1Offset] == expected);
    };
    // Pure red has Y = round(0.299 * 255) = 76; pure blue has Y = round(0.114 * 255) = 29.
    checkGray(ImgFrame::Type::RGB888i, 255, 0, 0, 76);
    checkGray(ImgFrame::Type::RGB888i, 0, 0, 255, 29);
    checkGray(ImgFrame::Type::BGR888i, 0, 0, 255, 76);
    checkGray(ImgFrame::Type::BGR888i, 255, 0, 0, 29);
    checkGray(ImgFrame::Type::RGB888p, 255, 0, 0, 76);
    checkGray(ImgFrame::Type::RGB888p, 0, 0, 255, 29);
    checkGray(ImgFrame::Type::BGR888p, 0, 0, 255, 76);
    checkGray(ImgFrame::Type::BGR888p, 255, 0, 0, 29);

    // Channel-order checks for RGB <-> BGR and round-trip through NV12/YUV420p.
    const auto [rgbSpecs, redRgb] = makeSolid(ImgFrame::Type::RGB888i, 255, 0, 0);
    const FrameSpecs bgrSpecs = getDstFrameSpecs(w, h, ImgFrame::Type::BGR888i);
    auto bgrOut = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(ImgFrame::Type::BGR888i, w, h));
    convert(rgbSpecs, bgrSpecs, ImgFrame::Type::RGB888i, ImgFrame::Type::BGR888i, redRgb, bgrOut);
    REQUIRE(bgrOut->getData()[0] == 0);
    REQUIRE(bgrOut->getData()[1] == 0);
    REQUIRE(bgrOut->getData()[2] == 255);

    for(const auto yuvType : {ImgFrame::Type::NV12, ImgFrame::Type::YUV420p}) {
        const FrameSpecs yuvSpecs = getDstFrameSpecs(w, h, yuvType);
        auto yuvMem = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(yuvType, w, h));
        convert(rgbSpecs, yuvSpecs, ImgFrame::Type::RGB888i, yuvType, redRgb, yuvMem);
        auto backBgr = std::make_shared<_ImageManipMemory>(getAlignedOutputFrameSize(ImgFrame::Type::BGR888i, w, h));
        convert(yuvSpecs, bgrSpecs, yuvType, ImgFrame::Type::BGR888i, yuvMem, backBgr);
        REQUIRE(backBgr->getData()[0] < 10);
        REQUIRE(backBgr->getData()[1] < 10);
        REQUIRE(backBgr->getData()[2] > 245);
    }
}
