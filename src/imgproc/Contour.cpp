#include "imgproc/Contour.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <stdexcept>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

namespace {

static_assert(sizeof(PointI) == 2 * sizeof(std::int32_t) && sizeof(PointF) == 2 * sizeof(float), "points are two packed coordinates");

ConstImageView pointRow(const PointI* points, std::size_t n) {
    return ConstImageView::wrap(points, n * sizeof(PointI), static_cast<int>(n), 1, static_cast<std::int64_t>(n * sizeof(PointI)), Elem::S32, 2);
}

ConstImageView pointRow(const PointF* points, std::size_t n) {
    return ConstImageView::wrap(points, n * sizeof(PointF), static_cast<int>(n), 1, static_cast<std::int64_t>(n * sizeof(PointF)), Elem::F32, 2);
}

template <typename T>
ImageView outputRow(std::vector<T>& v, Elem elem, int channels) {
    return ImageView::wrap(v.data(), v.size() * sizeof(T), static_cast<int>(v.size()), 1, static_cast<std::int64_t>(v.size() * sizeof(T)), elem, channels);
}

}  // namespace

const PointI* Contours::points(std::size_t i) const {
    return all.data() + starts.at(i);
}

std::size_t Contours::pointCount(std::size_t i) const {
    return static_cast<std::size_t>(sizes.at(count - 1 - i));
}

void findContours(const ConstImageView& image, ContourMode mode, Contours& out, int value) {
    const std::size_t cells = (static_cast<std::size_t>(image.width()) + 2) * (static_cast<std::size_t>(image.height()) + 2);
    if(out.scratch.size() < cells) out.scratch.resize(cells);
    const std::size_t guess = 1024 + 4 * (static_cast<std::size_t>(image.width()) + static_cast<std::size_t>(image.height()));
    if(out.all.size() < guess) out.all.resize(guess);
    if(out.sizes.size() < 256) out.sizes.resize(256);
    const ImageView scratch = ImageView::wrap(
        out.scratch.data(), out.scratch.size(), static_cast<int>(out.scratch.size()), 1, static_cast<std::int64_t>(out.scratch.size()), Elem::U8, 1);
    std::int32_t counts[2] = {-1, -1};
    std::int32_t status = 0;
    for(int attempt = 0; attempt < 2; ++attempt) {
        status = dai_contour_find(image.abi(),
                                  scratch.abi(),
                                  static_cast<std::int32_t>(mode),
                                  value,
                                  outputRow(out.all, Elem::S32, 2).abi(),
                                  outputRow(out.sizes, Elem::S32, 1).abi(),
                                  counts);
        const bool small = status == DAI_ERROR_SIZE && counts[0] >= 0
                           && (static_cast<std::size_t>(counts[0]) > out.all.size() || static_cast<std::size_t>(counts[1]) > out.sizes.size());
        if(!small) break;
        out.all.resize(std::max(out.all.size(), static_cast<std::size_t>(counts[0])));
        out.sizes.resize(std::max(out.sizes.size(), static_cast<std::size_t>(counts[1])));
    }
    out.count = 0;
    check(status, "findContours");
    out.count = static_cast<std::size_t>(counts[1]);
    out.starts.resize(out.count);
    std::size_t at = 0;
    for(std::size_t k = 0; k < out.count; ++k) {
        out.starts[out.count - 1 - k] = at;
        at += static_cast<std::size_t>(out.sizes[k]);
    }
}

double contourArea(const PointI* points, std::size_t n) {
    double area = 0.0;
    if(n > 0) check(dai_contour_area(pointRow(points, n).abi(), &area), "contourArea");
    return area;
}

RectI boundingRect(const PointI* points, std::size_t n) {
    std::array<std::int32_t, 4> r{};
    if(n > 0) check(dai_contour_bounding_rect(pointRow(points, n).abi(), r.data()), "boundingRect");
    return {r[0], r[1], r[2], r[3]};
}

RectI boundingRect(const PointF* points, std::size_t n) {
    std::array<std::int32_t, 4> r{};
    if(n > 0) check(dai_contour_bounding_rect(pointRow(points, n).abi(), r.data()), "boundingRect");
    return {r[0], r[1], r[2], r[3]};
}

RotatedRectF minAreaRect(const PointI* points, std::size_t n) {
    std::array<float, 5> r{};
    if(n > 0) check(dai_contour_min_area_rect(pointRow(points, n).abi(), r.data()), "minAreaRect");
    return {{r[0], r[1]}, r[2], r[3], r[4]};
}

std::array<PointF, 4> boxPoints(const RotatedRectF& rect) {
    const std::array<float, 5> r{rect.center.x, rect.center.y, rect.width, rect.height, rect.angle};
    std::array<float, 8> p{};
    check(dai_contour_box_points(r.data(), p.data()), "boxPoints");
    return {PointF{p[0], p[1]}, PointF{p[2], p[3]}, PointF{p[4], p[5]}, PointF{p[6], p[7]}};
}

void fillPoly(const ImageView& image, const PointI* points, std::size_t n, std::uint8_t value) {
    check(dai_contour_fill_poly(image.abi(), pointRow(points, n).abi(), value), "fillPoly");
}

void putText(const ImageView& image, const std::string& text, PointI org, const std::array<double, 4>& color) {
    if(text.empty()) return;
    if(text.size() > 65536) throw std::runtime_error("dai::imgproc::putText: text longer than 65536 bytes");
    check(dai_contour_put_text(
              image.abi(), reinterpret_cast<const std::uint8_t*>(text.data()), static_cast<std::int32_t>(text.size()), org.x, org.y, color.data()),
          "putText");
}

}  // namespace imgproc
}  // namespace dai
