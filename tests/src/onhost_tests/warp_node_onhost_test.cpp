#include <catch2/catch_all.hpp>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/Serialization.hpp"

namespace {
std::vector<dai::Point2f> meshPoints(int width, int height) {
    std::vector<dai::Point2f> points;
    for(int row = 0; row < height; ++row) {
        for(int col = 0; col < width; ++col) points.emplace_back(10.25f * col + 0.5f * row, 7.75f * row - 0.125f * col);
    }
    return points;
}

const std::vector<std::uint8_t>& meshAsset(dai::node::Warp& warp) {
    const auto asset = warp.getAssetManager().get("mesh");
    REQUIRE(asset != nullptr);
    REQUIRE(warp.properties.meshUri == asset->getRelativeUri());
    return asset->getData();
}
}  // namespace

TEST_CASE("Warp stores a mesh as rows of (y, x) floats padded to 16 bytes", "[warp]") {
    const auto [width, height] = GENERATE(std::make_pair(2, 2), std::make_pair(3, 3), std::make_pair(5, 4), std::make_pair(17, 13));
    CAPTURE(width, height);
    auto warp = std::make_shared<dai::node::Warp>();
    const auto points = meshPoints(width, height);
    warp->setWarpMesh(points, width, height);

    REQUIRE(warp->properties.meshWidth == width);
    REQUIRE(warp->properties.meshHeight == height);
    REQUIRE(warp->getAssetManager().get("mesh")->alignment == 64);
    const auto& data = meshAsset(*warp);
    const size_t rowBytes = (sizeof(float) * 2 * width + 15) / 16 * 16;
    REQUIRE(data.size() == rowBytes * height);
    for(int row = 0; row < height; ++row) {
        for(int col = 0; col < width; ++col) {
            float yx[2];
            std::memcpy(yx, data.data() + row * rowBytes + col * sizeof(yx), sizeof(yx));
            const auto& point = points[row * width + col];
            REQUIRE(yx[0] == point.y);
            REQUIRE(yx[1] == point.x);
        }
        for(size_t padding = sizeof(float) * 2 * width; padding < rowBytes; ++padding) REQUIRE(data[row * rowBytes + padding] == 0);
    }
}

TEST_CASE("Both setWarpMesh overloads store the same mesh, and a new mesh replaces the old one", "[warp]") {
    const auto points = meshPoints(5, 4);
    std::vector<std::pair<float, float>> pairs;
    pairs.reserve(points.size());
    for(const auto& point : points) pairs.emplace_back(point.x, point.y);

    auto fromPoints = std::make_shared<dai::node::Warp>();
    fromPoints->setWarpMesh(points, 5, 4);
    auto fromPairs = std::make_shared<dai::node::Warp>();
    fromPairs->setWarpMesh(pairs, 5, 4);
    REQUIRE(meshAsset(*fromPoints) == meshAsset(*fromPairs));

    fromPairs->setWarpMesh(meshPoints(3, 3), 3, 3);
    auto fresh = std::make_shared<dai::node::Warp>();
    fresh->setWarpMesh(meshPoints(3, 3), 3, 3);
    REQUIRE(fromPairs->properties.meshWidth == 3);
    REQUIRE(fromPairs->properties.meshHeight == 3);
    REQUIRE(meshAsset(*fromPairs) == meshAsset(*fresh));
}

TEST_CASE("Warp keeps its mesh when setWarpMesh gets too few points", "[warp]") {
    auto warp = std::make_shared<dai::node::Warp>();
    warp->setWarpMesh(meshPoints(3, 3), 3, 3);
    const auto before = meshAsset(*warp);
    REQUIRE_THROWS_AS(warp->setWarpMesh(meshPoints(3, 3), 4, 3), std::invalid_argument);
    REQUIRE(warp->properties.meshWidth == 3);
    REQUIRE(warp->properties.meshHeight == 3);
    REQUIRE(meshAsset(*warp) == before);
}

TEST_CASE("Warp settings survive each serialization format", "[warp]") {
    auto warp = std::make_shared<dai::node::Warp>();
    warp->setOutputSize(std::make_tuple(320, 200));
    warp->setNumFramesPool(7);
    warp->setMaxOutputFrameSize(320 * 200 * 3);
    warp->setHwIds({2, 0});
    warp->setInterpolation(dai::Interpolation::BICUBIC);
    warp->setWarpMesh(meshPoints(3, 2), 3, 2);
    REQUIRE(warp->getHwIds() == std::vector<int>{2, 0});
    REQUIRE(warp->getInterpolation() == dai::Interpolation::BICUBIC);

    const auto type = GENERATE(dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK);
    CAPTURE(type);
    std::vector<std::uint8_t> data;
    warp->properties.serialize(data, type);
    dai::WarpProperties copy;
    switch(type) {
        case dai::SerializationType::LIBNOP:
            REQUIRE(dai::utility::deserialize<dai::SerializationType::LIBNOP>(data.data(), data.size(), copy));
            break;
        case dai::SerializationType::JSON:
            REQUIRE(dai::utility::deserialize<dai::SerializationType::JSON>(data.data(), data.size(), copy));
            break;
        case dai::SerializationType::JSON_MSGPACK:
            REQUIRE(dai::utility::deserialize<dai::SerializationType::JSON_MSGPACK>(data.data(), data.size(), copy));
            break;
    }
    REQUIRE(copy.outputWidth == 320);
    REQUIRE(copy.outputHeight == 200);
    REQUIRE(copy.outputFrameSize == 320 * 200 * 3);
    REQUIRE(copy.numFramesPool == 7);
    REQUIRE(copy.meshWidth == 3);
    REQUIRE(copy.meshHeight == 2);
    REQUIRE(copy.meshUri == warp->properties.meshUri);
    REQUIRE(copy.warpHwIds == std::vector<int>{2, 0});
    REQUIRE(copy.interpolation == dai::Interpolation::BICUBIC);
}
