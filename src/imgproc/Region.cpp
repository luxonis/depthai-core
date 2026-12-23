#include "imgproc/Region.hpp"

#include <dai_imgproc.h>

#include <algorithm>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

std::uint8_t* WorkMemory::reserve(std::size_t bytes) {
    if(bytes > capacity) {
        buffer = allocateUninitialized(bytes);
        capacity = bytes;
    }
    return buffer.get();
}

void filterSpeckles(const ImageView& image, int maxSpeckleSize, int maxDiff, WorkMemory& work) {
    std::uint64_t bytes = 0;
    check(dai_region_speckle_work_bytes(image.width(), image.height(), &bytes), "filterSpeckles");
    check(dai_region_filter_speckles(image.abi(), maxSpeckleSize, maxDiff, work.reserve(static_cast<std::size_t>(bytes)), bytes), "filterSpeckles");
}

void floodFill4(const ImageView& image, PointI seed, std::uint8_t newValue) {
    check(dai_region_flood_fill4(image.abi(), seed.x, seed.y, newValue), "floodFill4");
}

void distanceL1(const ConstImageView& src, const ImageView& dst) {
    check(dai_region_distance_l1(src.abi(), dst.abi()), "distanceL1");
}

void distanceL2Precise(const ConstImageView& src, const ImageView& dst) {
    check(dai_region_distance_l2_precise(src.abi(), dst.abi()), "distanceL2Precise");
}

int connectedComponents8(const ConstImageView& src, const ImageView& labels, std::vector<ComponentStats>& stats) {
    static_assert(sizeof(ComponentStats) == 5 * sizeof(int), "ComponentStats is one row of 5 ints");
    const std::size_t guess = 64 + static_cast<std::size_t>(src.width()) * static_cast<std::size_t>(src.height()) / 1024;
    stats.resize(std::max(stats.size(), guess));
    std::int32_t count = 0;
    std::int32_t status = dai_region_components8(src.abi(), labels.abi(), &stats[0].left, static_cast<std::int32_t>(stats.size()), &count);
    if(status == DAI_ERROR_SIZE && static_cast<std::size_t>(count) > stats.size()) {
        stats.resize(static_cast<std::size_t>(count));
        status = dai_region_components8(src.abi(), labels.abi(), &stats[0].left, count, &count);
    }
    check(status, "connectedComponents8");
    stats.resize(static_cast<std::size_t>(count));
    return count;
}

RectI boundingRect(const ConstImageView& mask) {
    RectI r;
    check(dai_region_bounding_rect(mask.abi(), &r.x), "boundingRect");
    return r;
}

}  // namespace imgproc
}  // namespace dai
