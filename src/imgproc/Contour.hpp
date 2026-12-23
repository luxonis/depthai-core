#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
enum class ContourMode : int { External = 0, List = 1 };

struct RotatedRectF {
    PointF center;
    float width = 0.0f;
    float height = 0.0f;
    float angle = 0.0f;
};

class Contours {
   public:
    std::size_t size() const {
        return count;
    }
    bool empty() const {
        return size() == 0;
    }
    const PointI* points(std::size_t i) const;
    std::size_t pointCount(std::size_t i) const;

   private:
    friend void findContours(const ConstImageView& image, ContourMode mode, Contours& out, int value);
    std::vector<PointI> all;
    std::vector<std::int32_t> sizes;
    std::vector<std::size_t> starts;
    std::vector<std::uint8_t> scratch;
    std::size_t count = 0;
};

void findContours(const ConstImageView& image, ContourMode mode, Contours& out, int value = -1);
double contourArea(const PointI* points, std::size_t n);
RectI boundingRect(const PointI* points, std::size_t n);
RectI boundingRect(const PointF* points, std::size_t n);
RotatedRectF minAreaRect(const PointI* points, std::size_t n);
std::array<PointF, 4> boxPoints(const RotatedRectF& rect);
void fillPoly(const ImageView& image, const PointI* points, std::size_t n, std::uint8_t value);
void putText(const ImageView& image, const std::string& text, PointI org, const std::array<double, 4>& color);
}  // namespace imgproc
}  // namespace dai
