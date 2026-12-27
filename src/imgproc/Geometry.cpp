#include "imgproc/Geometry.hpp"

#include <dai_imgproc.h>

#include <algorithm>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {

RectI RectI::intersect(const RectI& o) const {
    if(empty() || o.empty()) return {};
    const RectI& xMin = x < o.x ? *this : o;
    const RectI& xMax = x < o.x ? o : *this;
    const RectI& yMin = y < o.y ? *this : o;
    const RectI& yMax = y < o.y ? o : *this;
    if((xMin.x < 0 && xMin.x + xMin.width < xMax.x) || (yMin.y < 0 && yMin.y + yMin.height < yMax.y)) return {};
    RectI r{xMax.x, yMax.y, std::min(xMin.width - (xMax.x - xMin.x), xMax.width), std::min(yMin.height - (yMax.y - yMin.y), yMax.height)};
    return r.empty() ? RectI{} : r;
}

RectI RectI::unite(const RectI& o) const {
    if(empty()) return o;
    if(o.empty()) return *this;
    const int x1 = std::min(x, o.x);
    const int y1 = std::min(y, o.y);
    return {x1, y1, std::max(x + width, o.x + o.width) - x1, std::max(y + height, o.y + o.height) - y1};
}

Mat3 Mat3::operator*(const Mat3& o) const {
    Mat3 out;
    check(dai_imgproc_mat3_mul(m.data(), o.m.data(), out.m.data()), "Mat3::operator*");
    return out;
}

Mat3 Mat3::transposed() const {
    return Mat3({m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]});
}

bool Mat3::invert(Mat3& out) const {
    std::int32_t invertible = 0;
    check(dai_imgproc_mat3_invert(m.data(), out.m.data(), &invertible), "Mat3::invert");
    return invertible != 0;
}

}  // namespace imgproc
}  // namespace dai
