#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <cstdint>
#include <vector>

#include "imgproc/Convert.hpp"
#include "imgproc/Image.hpp"
#include "pipeline/utilities/Alignment/ImageAlignCpu.hpp"

namespace {

std::vector<float> remapped(dai::imgproc::Interp interpolation) {
    using dai::imgproc::Elem;
    using dai::imgproc::Image;
    Image source32(6, 6, Elem::F32, 1);
    for(int y = 0; y < 6; y++) {
        for(int x = 0; x < 6; x++) source32.view().row<float>(y)[x] = 10.0f * static_cast<float>(x) + static_cast<float>(y);
    }
    Image source(6, 6, Elem::F16, 1);
    dai::imgproc::convertScale(source32.view(), source.view());
    Image mapX(3, 1, Elem::F32, 1), mapY(3, 1, Elem::F32, 1);
    const float xs[3] = {2.25f, 2.0f, 9.0f};  // between two pixels, on a pixel, outside the source
    for(int i = 0; i < 3; ++i) {
        mapX.view().row<float>(0)[i] = xs[i];
        mapY.view().row<float>(0)[i] = 2.0f;
    }
    Image output(3, 1, Elem::F16, 1), output32(3, 1, Elem::F32, 1);
    dai::detail::FrameMap map(mapX.view(), mapY.view(), {interpolation});
    dai::detail::remapGrayF16(source.view(), output.view(), map);
    dai::imgproc::convertScale(output.view(), output32.view());
    const float* row = output32.view().row<float>(0);
    return {row[0], row[1], row[2]};
}

}  // namespace

// Align remapped GRAYF16 with nearest neighbour whatever interpolation was set
TEST_CASE("Align remaps GRAYF16 with the set interpolation and NaN outside the source", "[Align]") {
    const auto nearest = remapped(dai::imgproc::Interp::Nearest);
    CHECK(nearest[0] == 22.0f);
    CHECK(nearest[1] == 22.0f);
    CHECK(std::isnan(nearest[2]));

    const auto bilinear = remapped(dai::imgproc::Interp::Linear);
    CHECK(bilinear[0] == 24.5f);
    CHECK(bilinear[1] == 22.0f);
    CHECK(std::isnan(bilinear[2]));

    const auto bicubic = remapped(dai::imgproc::Interp::Cubic);
    CHECK(bicubic[1] == 22.0f);
    CHECK(std::isnan(bicubic[2]));
}

TEST_CASE("Align gathers a depth group frame through the composed offset map and directly through the maps", "[Align]") {
    constexpr int kDepthStride = 5;
    const dai::imgproc::Size alignedSize{3, 2};
    const std::vector<std::ptrdiff_t> alignedOffsets = {0, 1, 2, 3, -1, 5};
    const std::vector<int> shiftSources = {1, dai::detail::kNoShiftSource, 2, 5, 4, 3};
    const std::vector<std::ptrdiff_t> rectifiedOffsets = {0, 3, kDepthStride + 2, -1, 1, 2 * kDepthStride + 3};
    const std::vector<std::uint8_t> expected = {13, 0, 22, 33, 0, 0};

    for(const int frameStride : {kDepthStride, 8}) {
        CAPTURE(frameStride);
        std::vector<uint8_t> source(3 * frameStride, 255);
        for(int y = 0; y < 3; ++y) {
            for(int x = 0; x < 4; ++x) source[y * frameStride + x] = static_cast<uint8_t>(10 * (y + 1) + x);
        }
        const auto rectifiedFrameOffsets = dai::detail::restrideOffsets(rectifiedOffsets.data(), rectifiedOffsets.size(), kDepthStride, frameStride);
        CHECK(rectifiedFrameOffsets == std::vector<int32_t>{0, 3, frameStride + 2, -1, 1, 2 * frameStride + 3});
        const dai::detail::ShiftedSourceLookup<std::ptrdiff_t> lookup{alignedOffsets.data(), shiftSources.data(), rectifiedFrameOffsets.data()};

        std::vector<int32_t> offsets;
        dai::detail::composeSourceOffsets(lookup, alignedSize, offsets);
        dai::imgproc::Image throughComposedMap(alignedSize.width, alignedSize.height, dai::imgproc::Elem::U8, 1);
        dai::detail::gatherPlane(source.data(), throughComposedMap.view(), [&](size_t i) { return offsets[i]; });
        CHECK(std::vector<std::uint8_t>(throughComposedMap.view().data(), throughComposedMap.view().data() + 6) == expected);

        dai::imgproc::Image throughMaps(alignedSize.width, alignedSize.height, dai::imgproc::Elem::U8, 1);
        dai::detail::gatherPlane(source.data(), throughMaps.view(), lookup);
        CHECK(std::vector<std::uint8_t>(throughMaps.view().data(), throughMaps.view().data() + 6) == expected);
    }
}
