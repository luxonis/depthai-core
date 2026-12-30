#pragma once
#include <set>

#include "parser_law.hpp"

struct Object {
    double x, y, w, h;  // Centre and size in pixels
    float score;
    int label;
    std::vector<std::array<double, 2>> points;
    int id = 0;
};
// Objects in different 64 x 64 cells, so that two objects have an IoU below 0.4. float32 cannot change a decision: no side is within 1/8 px of a whole pixel,
// and the scores are all different and never a multiple of 1/1024
inline std::vector<Object> objects(Rand& r, int width, int height, int maxCount, double minSize = 10) {
    std::vector<int> cells((width / 64) * (height / 64));
    std::iota(cells.begin(), cells.end(), 0);
    shuffle(r, cells);
    std::vector<Object> v(r.integer(0, std::min(maxCount, static_cast<int>(cells.size()))));
    for(size_t i = 0; i < v.size(); ++i) {
        const int column = cells[i] % (width / 64), row = cells[i] / (width / 64);
        const double x = column * 64 + 32 + r.real(-22, 22), y = row * 64 + 32 + r.real(-22, 22);
        const double w = r.real(minSize, 44), h = r.real(minSize, 44), score = 0.2 + 0.75 * (i + r.real(0, 0.9)) / v.size();
        const auto side = [](double p) { return std::floor(p * 4) / 4 + .125; };
        const double x1 = side(x - w / 2), y1 = side(y - h / 2), x2 = side(x + w / 2), y2 = side(y + h / 2);
        v[i] = {(x1 + x2) / 2,
                (y1 + y2) / 2,
                x2 - x1,
                y2 - y1,
                static_cast<float>((std::floor(score * 1024) + .5) / 1024),
                r.integer(0, 1),
                {},
                static_cast<int>(i)};
        for(int k = 0; k < 5; ++k) v[i].points.push_back({r.integer(0, width - 1) + 0.5, r.integer(0, height - 1) + 0.5});
    }
    return v;
}
inline std::vector<Object> kept(std::vector<Object> v, float threshold, size_t limit = 1000) {
    v.erase(std::remove_if(v.begin(), v.end(), [&](const Object& o) { return !(o.score > threshold); }), v.end());
    std::sort(v.begin(), v.end(), [](const Object& a, const Object& b) { return a.score > b.score; });
    if(v.size() > limit) v.resize(limit);
    return v;
}
// Each object is written at 1 to 4 random anchors. The others are up to 0.5 px away and have a lower score, but often a higher one than a weaker object.
template <class F>
void writeEach(Rand& r, const std::vector<Object>& all, size_t anchors, F writeOne) {
    std::set<size_t> used;
    for(const auto& o : all) {
        for(int copy = 0, copies = r.integer(1, 4); copy < copies; ++copy) {
            size_t a = used.empty() ? 0 : r.g() % anchors;
            while(!used.insert(a).second) a = (a + 1) % anchors;
            Object c = o;
            if(copy > 0) c.x += r.real(-.5, .5), c.y += r.real(-.5, .5), c.score *= static_cast<float>(r.real(0.7, 0.99));
            writeOne(a, c);
        }
    }
}
inline Object clipped(Object o, double width, double height) {
    const double x1 = std::max(0., o.x - o.w / 2), y1 = std::max(0., o.y - o.h / 2), x2 = std::min(width, o.x + o.w / 2), y2 = std::min(height, o.y + o.h / 2);
    o.x = (x1 + x2) / 2, o.y = (y1 + y2) / 2, o.w = x2 - x1, o.h = y2 - y1;
    return o;
}
inline void checkBox(const dai::ImgDetection& d, const Object& o, double width, double height, double eps) {
    const auto b = d.getBoundingBox();
    CHECK_THAT(b.center.x, WithinAbs(o.x / width, eps));
    CHECK_THAT(b.center.y, WithinAbs(o.y / height, eps));
    CHECK_THAT(b.size.width, WithinAbs(o.w / width, eps));
    CHECK_THAT(b.size.height, WithinAbs(o.h / height, eps));
    CHECK(b.angle == 0);
    CHECK_THAT(d.confidence, WithinAbs(o.score, 1e-6));
    CHECK_THAT(d.xmin, WithinAbs((o.x - o.w / 2) / width, 2 * eps));
    CHECK_THAT(d.ymax, WithinAbs((o.y + o.h / 2) / height, 2 * eps));
}

using Box = std::array<double, 4>;  // x, y, width, height

inline std::vector<int> best(const Floats& scores) {  // Indices, the best score first
    std::vector<int> v(scores.size());
    std::iota(v.begin(), v.end(), 0);
    std::stable_sort(v.begin(), v.end(), [&](int a, int b) { return scores[a] > scores[b]; });
    return v;
}
// The definition of the NMS: a box stays when its IoU with each better box that stays is at most the limit. A box that is a point has the IoU 1 with it.
inline std::vector<int> greedy(const std::vector<Box>& boxes, const std::vector<int>& order, double limit, int pixel) {
    std::vector<int> kept;
    for(const int i : order) {
        const auto free = [&](int k) {
            const auto &a = boxes[i], &b = boxes[k];
            const double w = std::min(a[0] + a[2], b[0] + b[2]) + pixel - std::max(a[0], b[0]),
                         h = std::min(a[1] + a[3], b[1] + b[3]) + pixel - std::max(a[1], b[1]);
            const double both = w > 0 && h > 0 ? w * h : 0, either = (a[2] + pixel) * (a[3] + pixel) + (b[2] + pixel) * (b[3] + pixel) - both;
            return either == 0 ? limit >= 1 : both <= limit * either;
        };
        if(std::all_of(kept.begin(), kept.end(), free)) kept.push_back(i);
    }
    return kept;
}
