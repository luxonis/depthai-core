#include <algorithm>
#include <array>
#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <cstdlib>
#include <vector>

#include "imgproc/Arith.hpp"
#include "imgproc/Color.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Remap.hpp"
#include "pipeline/utilities/Stitching/FixedBlender.hpp"

namespace {

using dai::imgproc::Elem;
using dai::imgproc::Image;

using Pixel = std::array<std::uint8_t, 3>;

Image filled(int width, int height, int channels, double value) {
    Image image(width, height, Elem::U8, channels);
    dai::imgproc::setTo(image.view(), {value, value, value, value});
    return image;
}

Image columns(int width, int height, int begin, int end) {
    Image image = filled(width, height, 1, 0.0);
    dai::imgproc::setTo(image.view().roi({begin, 0, end - begin, height}), {255, 255, 255, 255});
    return image;
}

dai::utilities::FixedBlender::Source flatSource(dai::imgproc::PointI tl, const Image& seamMask) {
    const auto size = seamMask.view().size();
    Image mapX(size.width, size.height, Elem::F32, 1);
    Image mapY(size.width, size.height, Elem::F32, 1);
    for(int y = 0; y < size.height; ++y) {
        for(int x = 0; x < size.width; ++x) {
            mapX.view().row<float>(y)[x] = static_cast<float>(x);
            mapY.view().row<float>(y)[x] = static_cast<float>(y);
        }
    }
    dai::utilities::FixedBlender::Source source;
    source.tl = tl;
    source.mask = filled(size.width, size.height, 1, 255.0);
    source.seamMask = Image(size.width, size.height, Elem::U8, 1);
    dai::imgproc::copy(seamMask.view(), source.seamMask.view());
    source.map = dai::imgproc::FixedMap::fromFloat(mapX.view(), mapY.view());
    return source;
}

std::vector<dai::utilities::FixedBlender::Source> sources(dai::utilities::FixedBlender::Source a, dai::utilities::FixedBlender::Source b) {
    std::vector<dai::utilities::FixedBlender::Source> list;
    list.push_back(std::move(a));
    list.push_back(std::move(b));
    return list;
}

Pixel at(const Image& image, int x, int y) {
    const auto* p = image.view().row<std::uint8_t>(y) + 3 * x;
    return {p[0], p[1], p[2]};
}

Image blend(dai::utilities::FixedBlender& blender, const dai::imgproc::RectI& canvas, const std::vector<const Image*>& images) {
    std::vector<dai::imgproc::ConstImageView> views;
    for(const auto* image : images) views.push_back(image->view());
    Image result(canvas.width, canvas.height, Elem::U8, 3);
    blender.blend(views, result.view());
    return result;
}

}  // namespace

TEST_CASE("Fixed blender ramps across an overlap narrower than its band", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 220, 16};
    const Image leftSeam = columns(120, 16, 0, 110);
    const Image rightSeam = columns(120, 16, 10, 120);
    const Image dark = filled(120, 16, 3, 50.0);
    const Image bright = filled(120, 16, 3, 150.0);

    dai::utilities::FixedBlender blender;
    blender.prepare(canvas, sources(flatSource({0, 0}, leftSeam), flatSource({100, 0}, rightSeam)), 61, dai::imgproc::Border::Reflect);
    const Image result = blend(blender, canvas, {&dark, &bright});

    REQUIRE(at(result, 0, 8) == Pixel{50, 50, 50});
    REQUIRE(at(result, 219, 8) == Pixel{150, 150, 150});
    int largestStep = 0;
    for(int x = 1; x < canvas.width; ++x) largestStep = std::max(largestStep, std::abs(at(result, x, 8)[0] - at(result, x - 1, 8)[0]));
    REQUIRE(largestStep <= 15);
}

TEST_CASE("Fixed blender samples a source that contributes at both ends of the canvas", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 300, 8};
    Image endsSeam = columns(300, 8, 0, 50);
    dai::imgproc::setTo(endsSeam.view().roi({250, 0, 50, 8}), {255, 255, 255, 255});
    const Image middleSeam = columns(300, 8, 50, 250);

    Image ramp(300, 8, Elem::U8, 3);
    for(int x = 0; x < 300; ++x)
        dai::imgproc::setTo(ramp.view().roi({x, 0, 1, 8}),
                            {static_cast<double>(x * 255 / 299), static_cast<double>(x * 255 / 299), static_cast<double>(x * 255 / 299), 0});
    const Image gray = filled(300, 8, 3, 77.0);

    dai::utilities::FixedBlender blender;
    blender.prepare(canvas, sources(flatSource({0, 0}, endsSeam), flatSource({0, 0}, middleSeam)), 5, dai::imgproc::Border::Reflect);
    const Image result = blend(blender, canvas, {&ramp, &gray});
    for(const int x : {0, 20, 280, 299}) REQUIRE(at(result, x, 4) == at(ramp, x, 4));
    REQUIRE(at(result, 150, 4) == Pixel{77, 77, 77});
}

TEST_CASE("Fixed blender limits the exposure gain of a far darker overlap", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 150, 8};
    const Image full = filled(100, 8, 1, 255.0);
    const Image dark = filled(100, 8, 3, 2.0);
    const Image bright = filled(100, 8, 3, 120.0);

    dai::utilities::FixedBlender blender;
    auto list = sources(flatSource({0, 0}, full), flatSource({50, 0}, full));
    blender.prepareBlended(canvas, std::move(list), {dark.view(), bright.view()}, dai::imgproc::SeamMethod::None, -1.0, dai::imgproc::Border::Reflect);
    const Image result = blend(blender, canvas, {&dark, &bright});

    REQUIRE(at(result, 0, 4)[0] <= 4);
    REQUIRE(at(result, 149, 4)[0] >= 60);
}

TEST_CASE("Fixed blender follows the exposure after a first group captured before it settled", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 150, 8};
    const Image full = filled(100, 8, 1, 255.0);
    const Image light = filled(100, 8, 3, 120.0);
    const Image half = filled(100, 8, 3, 60.0);

    // The second camera starts at half the brightness it has once its auto exposure has settled
    dai::utilities::FixedBlender blender;
    auto list = sources(flatSource({0, 0}, full), flatSource({50, 0}, full));
    blender.prepareBlended(canvas, std::move(list), {light.view(), half.view()}, dai::imgproc::SeamMethod::None, -1.0, dai::imgproc::Border::Reflect);
    const Image first = blend(blender, canvas, {&light, &half});
    REQUIRE(std::abs(at(first, 0, 4)[0] - at(first, 149, 4)[0]) <= 2);
    REQUIRE(at(blend(blender, canvas, {&light, &half}), 0, 4) == at(first, 0, 4));

    Image result;
    for(int frame = 0; frame < 60; ++frame) result = blend(blender, canvas, {&light, &light});
    REQUIRE(std::abs(at(result, 0, 4)[0] - 120) <= 2);
    REQUIRE(std::abs(at(result, 149, 4)[0] - 120) <= 2);
}

TEST_CASE("Fixed blender blends gray inputs as their BGR copies", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 150, 8};
    const Image full = filled(100, 8, 1, 255.0);
    Image grayA(100, 8, Elem::U8, 1);
    Image grayB(100, 8, Elem::U8, 1);
    for(int x = 0; x < 100; ++x) {
        dai::imgproc::setTo(grayA.view().roi({x, 0, 1, 8}), {static_cast<double>(40 + x), 0, 0, 0});
        dai::imgproc::setTo(grayB.view().roi({x, 0, 1, 8}), {static_cast<double>(200 - x), 0, 0, 0});
    }
    Image bgrA(100, 8, Elem::U8, 3);
    Image bgrB(100, 8, Elem::U8, 3);
    dai::imgproc::grayToBgr(grayA.view(), bgrA.view());
    dai::imgproc::grayToBgr(grayB.view(), bgrB.view());

    dai::utilities::FixedBlender grayBlender;
    auto grayList = sources(flatSource({0, 0}, full), flatSource({50, 0}, full));
    grayBlender.prepareBlended(
        canvas, std::move(grayList), {grayA.view(), grayB.view()}, dai::imgproc::SeamMethod::Voronoi, -1.0, dai::imgproc::Border::Reflect);
    dai::utilities::FixedBlender bgrBlender;
    auto bgrList = sources(flatSource({0, 0}, full), flatSource({50, 0}, full));
    bgrBlender.prepareBlended(canvas, std::move(bgrList), {bgrA.view(), bgrB.view()}, dai::imgproc::SeamMethod::Voronoi, -1.0, dai::imgproc::Border::Reflect);
    for(int frame = 0; frame < 3; ++frame) {
        const Image fromGray = blend(grayBlender, canvas, {&grayA, &grayB});
        const Image fromBgr = blend(bgrBlender, canvas, {&bgrA, &bgrB});
        for(int y = 0; y < canvas.height; ++y)
            for(int x = 0; x < canvas.width; ++x) REQUIRE(at(fromGray, x, y) == at(fromBgr, x, y));
    }
}

TEST_CASE("Fixed blender feather ramps over half the kernel width around the seam", "[Stitching]") {
    const dai::imgproc::RectI canvas{0, 0, 200, 16};
    const Image leftSeam = columns(160, 16, 0, 100);
    const Image rightSeam = columns(160, 16, 60, 160);
    const Image zero = filled(160, 16, 3, 0.0);
    const Image full = filled(160, 16, 3, 200.0);

    dai::utilities::FixedBlender blender;
    blender.prepare(canvas, sources(flatSource({0, 0}, leftSeam), flatSource({40, 0}, rightSeam)), 21, dai::imgproc::Border::Reflect);
    const Image result = blend(blender, canvas, {&zero, &full});
    // Seam is at x = 100 with kernel = 21 (half-width = 10): at distance >= 12 from the seam the ramp has settled.
    REQUIRE(at(result, 85, 8)[0] == 0);
    REQUIRE(at(result, 115, 8)[0] == 200);
    REQUIRE(at(result, 95, 8)[0] > 0);
    REQUIRE(at(result, 95, 8)[0] < 100);
    REQUIRE(at(result, 105, 8)[0] > 100);
    REQUIRE(at(result, 105, 8)[0] < 200);
}
