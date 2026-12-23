#pragma once

#include <cstddef>
#include <vector>

#include "imgproc/Image.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
class WorkMemory {
   public:
    std::uint8_t* reserve(std::size_t bytes);
    std::size_t size() const {
        return capacity;
    }

   private:
    std::unique_ptr<std::uint8_t[]> buffer;
    std::size_t capacity = 0;
};

void filterSpeckles(const ImageView& image, int maxSpeckleSize, int maxDiff, WorkMemory& work);

void floodFill4(const ImageView& image, PointI seed, std::uint8_t newValue);

void distanceL1(const ConstImageView& src, const ImageView& dst);
void distanceL2Precise(const ConstImageView& src, const ImageView& dst);

struct ComponentStats {
    int left = 0;
    int top = 0;
    int width = 0;
    int height = 0;
    int area = 0;
};

int connectedComponents8(const ConstImageView& src, const ImageView& labels, std::vector<ComponentStats>& stats);

RectI boundingRect(const ConstImageView& mask);
}  // namespace imgproc
}  // namespace dai
