#pragma once
#include <functional>
#include <map>
#include <mutex>
#include <numeric>
#include <set>

#include "../../../helpers/law_test.hpp"

using Config = dai::ImgDetectionsFilterConfig;
using Mode = Config::OverlapMode;
using View = dai::ImgTransformation;
using Round = std::vector<std::shared_ptr<dai::ImgDetections>>;
using Masks = std::vector<std::shared_ptr<dai::ImgFrame>>;
using P = std::array<double, 2>;
using V3 = std::array<double, 3>;
using Quad = std::array<P, 4>;

inline double wide(float v) {
    return static_cast<double>(v);
}

struct Box {
    double x = 0, y = 0, w = 0, h = 0, angle = 0;
};
inline Quad corners(const Box& b) {
    const double turn = b.angle / 90, a = turn * std::acos(0.0);
    const bool quarter = turn == std::round(turn);
    const double c = quarter ? std::round(std::cos(a)) : std::cos(a), s = quarter ? std::round(std::sin(a)) : std::sin(a);
    Quad q{{{-b.w, -b.h}, {b.w, -b.h}, {b.w, b.h}, {-b.w, b.h}}};
    for(auto& p : q) p = {b.x + (p[0] * c - p[1] * s) / 2, b.y + (p[0] * s + p[1] * c) / 2};
    return q;
}
inline Box quarterTurns(Box b, double k) {
    b.angle += 90 * k;
    if(std::fmod(k, 2) != 0) std::swap(b.w, b.h);
    return b;
}
inline Box standard(const Box& b) {
    return quarterTurns(b, -std::ceil(b.angle / 90 - 0.5));
}
inline std::array<double, 4> bounds(const Quad& q) {
    std::array<double, 4> b{q[0][0], q[0][1], q[0][0], q[0][1]};
    for(const auto& p : q) b = {std::min(b[0], p[0]), std::min(b[1], p[1]), std::max(b[2], p[0]), std::max(b[3], p[1])};
    return b;
}
inline double maxCornerDistance(const Box& a, const Box& b) {
    double worst = 0;
    for(const auto& p : corners(a)) {
        double best = 1e30;
        for(const auto& q : corners(b)) best = std::min(best, std::hypot(p[0] - q[0], p[1] - q[1]));
        worst = std::max(worst, best);
    }
    return worst;
}
inline double cross(P a, P b, P c) {
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}
inline double commonArea(const Box& first, const Box& second) {
    const auto snap = [](double value) { return std::abs(value) < 1e-9 ? 0. : value; };
    const Quad q[2] = {corners(first), corners(second)};
    double twice = 0;
    for(int side = 0; side < 2; ++side) {
        for(int e = 0; e < 4; ++e) {
            const P a = q[side][e], b = q[side][(e + 1) % 4];
            double from = 0, to = 1;
            for(int k = 0; k < 4 && from < to; ++k) {
                const P u = q[1 - side][k], v = q[1 - side][(k + 1) % 4];
                const double da = snap(cross(u, v, a)), db = snap(cross(u, v, b));
                const bool sameEdge = da == 0 && db == 0;
                const bool counted = side == 0 && (b[0] - a[0]) * (v[0] - u[0]) + (b[1] - a[1]) * (v[1] - u[1]) >= 0;
                if((da < 0 && db < 0) || (sameEdge && !counted)) to = 0;
                if(da < 0 && db >= 0) from = std::max(from, da / (da - db));
                if(da >= 0 && db < 0) to = std::min(to, da / (da - db));
            }
            if(from < to) twice += (to - from) * (a[0] * b[1] - a[1] * b[0]);
        }
    }
    return twice / 2;
}

template <class M>
V3 times(const M& m, V3 v, bool transposed = false) {
    V3 out{};
    for(int i = 0; i < 9; ++i) out[i / 3] += static_cast<double>(transposed ? m[i % 3][i / 3] : m[i / 3][i % 3]) * v[i % 3];
    return out;
}
inline P solve(const Mat3& m, P p) {
    V3 c[3];
    for(int i = 0; i < 9; ++i) c[i % 3][i / 3] = wide(m[i / 3][i % 3]);
    const V3 v{p[0], p[1], 1};
    const auto det = [](V3 a, V3 b, V3 d) {
        return a[0] * (b[1] * d[2] - b[2] * d[1]) - a[1] * (b[0] * d[2] - b[2] * d[0]) + a[2] * (b[0] * d[1] - b[1] * d[0]);
    };
    const double last = det(c[0], c[1], v);
    return {det(v, c[1], c[2]) / last, det(c[0], v, c[2]) / last};
}
inline P lens(const std::vector<float>& d, P p) {
    if(d.empty()) return p;
    const std::vector<double> k(d.begin(), d.end());
    const double x = p[0], y = p[1], r = x * x + y * y, radial = 1 + r * (k[0] + r * (k[1] + r * k[4]));
    return {x * radial + 2 * k[2] * x * y + k[3] * (r + 2 * x * x), y * radial + k[2] * (r + 2 * y * y) + 2 * k[3] * x * y};
}
inline P withoutLens(const std::vector<float>& d, P p) {
    if(d.empty()) return p;
    if(std::hypot(p[0], p[1]) > 1.25) return {NAN, NAN};
    const auto step = 1e-6;
    P q = p;
    for(int i = 0; i < 15; ++i) {
        const P f = lens(d, q), fx = lens(d, {q[0] + step, q[1]}), fy = lens(d, {q[0], q[1] + step});
        const double a = (fx[0] - f[0]) / step, b = (fy[0] - f[0]) / step, c = (fx[1] - f[1]) / step, e = (fy[1] - f[1]) / step, det = a * e - b * c;
        if(det == 0) return {NAN, NAN};
        q = {q[0] - (e * (f[0] - p[0]) - b * (f[1] - p[1])) / det, q[1] - (a * (f[1] - p[1]) - c * (f[0] - p[0])) / det};
    }
    return q;
}
struct Path {
    Mat3 fromM, fromK, toM, toK;
    std::vector<float> fromLens, toLens;
    std::vector<std::vector<float>> fromR, toR;
    bool same;
    Path(const View& from, const View& to)
        : fromM(from.getMatrix()),
          fromK(from.getSourceIntrinsicMatrix()),
          toM(to.getMatrix()),
          toK(to.getSourceIntrinsicMatrix()),
          fromLens(from.getDistortionCoefficients()),
          toLens(to.getDistortionCoefficients()),
          fromR(from.getExtrinsics().rotationMatrix),
          toR(to.getExtrinsics().rotationMatrix),
          same(dai::utility::serialize(from) == dai::utility::serialize(to)) {}
    std::optional<P> operator()(P p) const {
        if(same) return p;
        p = solve(fromK, solve(fromM, p));
        const P ideal = withoutLens(fromLens, p);
        V3 ray = times(toR, times(fromR, {ideal[0], ideal[1], 1}), true);
        if(ray[2] <= 0) return std::nullopt;
        p = lens(toLens, {ray[0] / ray[2], ray[1] / ray[2]});
        ray = times(toM, times(toK, {p[0], p[1], 1}));
        return P{ray[0] / ray[2], ray[1] / ray[2]};
    }
};

inline dai::Extrinsics pose(double yaw, double pitch, double roll, float translation = 0) {
    const double cy = std::cos(yaw), sy = std::sin(yaw), cp = std::cos(pitch), sp = std::sin(pitch), cr = std::cos(roll), sr = std::sin(roll);
    const double m[3][3] = {
        {cy * cr + sy * sp * sr, sy * sp * cr - cy * sr, sy * cp}, {cp * sr, cp * cr, -sp}, {cy * sp * sr - sy * cr, sy * sr + cy * sp * cr, cy * cp}};
    Mat4 e{{{0, 0, 0, translation}, {0, 0, 0, -translation}, {0, 0, 0, translation}, {0, 0, 0, 1}}};
    for(int i = 0; i < 9; ++i) e[i / 3][i % 3] = static_cast<float>(m[i / 3][i % 3]);
    return {e, dai::CameraBoardSocket::CAM_A};
}

struct Item {
    std::size_t key = 0, index = 0;
    dai::ImgDetection source;
    Box box;
    bool exact = true;
    double share = 1;
    std::vector<Item> group{};
    bool free = true;
};
struct Expected {
    std::vector<Item> items;
    std::vector<int> mask;
    std::size_t width = 0, height = 0;
    double margin = 1e30;
    int averaged = 0, suppressed = 0, hidden = 0, refused = 0, behind = 0, lost = 0;
};

inline Box tightest(const Quad& q, Expected& e) {
    std::vector<Box> all;
    for(int i = 0; i < 4; ++i) {
        const double a = std::atan2(q[(i + 1) % 4][1] - q[i][1], q[(i + 1) % 4][0] - q[i][0]), c = std::cos(a), s = std::sin(a);
        Quad turned;
        for(int k = 0; k < 4; ++k) turned[k] = {q[k][0] * c + q[k][1] * s, q[k][1] * c - q[k][0] * s};
        const auto b = bounds(turned);
        const double u = (b[0] + b[2]) / 2, v = (b[1] + b[3]) / 2;
        all.push_back(standard({u * c - v * s, u * s + v * c, b[2] - b[0], b[3] - b[1], a * 90 / std::acos(0.0)}));
    }
    const Box best = *std::min_element(all.begin(), all.end(), [](const Box& a, const Box& b) { return a.w * a.h < b.w * b.h; });
    for(const auto& b : all)
        if(maxCornerDistance(b, best) > 1e-3) e.margin = best.w + best.h > 0 ? std::min(e.margin, 50 * (b.w * b.h - best.w * best.h) / (best.w + best.h)) : 0;
    e.margin = std::isfinite(best.w + best.h) ? std::min(e.margin, 45 - std::abs(best.angle)) : 0;
    return best;
}
inline Box pixelBox(const dai::ImgDetection& d, std::pair<std::size_t, std::size_t> size) {
    if(!d.boundingBox)
        return {(wide(d.xmin) + wide(d.xmax)) / 2 * size.first,
                (wide(d.ymin) + wide(d.ymax)) / 2 * size.second,
                (wide(d.xmax) - wide(d.xmin)) * size.first,
                (wide(d.ymax) - wide(d.ymin)) * size.second,
                0};
    const auto& b = *d.boundingBox;
    const bool pixels = b.center.hasNormalized && !b.center.normalized;
    const double w = pixels ? 1 : size.first, h = pixels ? 1 : size.second;
    return standard({wide(b.center.x) * w, wide(b.center.y) * h, wide(b.size.width) * w, wide(b.size.height) * h, wide(b.angle)});
}

inline bool better(const Item& a, const Item& b) {
    return a.source.confidence > b.source.confidence;
}
inline double visibleShare(const Item& i, const dai::ImgFrame& mask, Expected& e) {
    int count = 0;
    const auto q = corners(i.box);
    const auto pixels = mask.getData();
    for(std::size_t y = 0; y < mask.getHeight(); ++y) {
        for(std::size_t x = 0; x < mask.getWidth(); ++x) {
            if(pixels[mask.fb.p1Offset + y * mask.getStride() + x] == 0) continue;
            double depth = 1e30;
            for(int k = 0; k < 4; ++k) {
                const P a = q[k], b = q[(k + 1) % 4];
                const double length = std::hypot(b[0] - a[0], b[1] - a[1]);
                if(length > 0) depth = std::min(depth, cross(a, b, {x + .5, y + .5}) / length);
            }
            if(depth == 1e30) depth = -std::hypot(x + .5 - q[0][0], y + .5 - q[0][1]);
            if(!i.exact) e.margin = std::min(e.margin, std::abs(depth));
            count += depth >= 0;
        }
    }
    const double area = i.box.w * i.box.h, share = area > 0 ? count / area : count > 0;
    if(!i.exact) e.margin = std::min(e.margin, 10 * std::abs(share - 1));
    return std::min(1.0, share);
}
inline void paint(const Round& in, const std::optional<View>& reference, std::pair<std::size_t, std::size_t> canvas, Expected& e) {
    for(std::size_t key = 0; key < in.size(); ++key) {
        const auto bytes = in[key]->getMaskData();
        if(!bytes) continue;
        const std::size_t w = in[key]->getSegmentationMaskWidth(), h = in[key]->getSegmentationMaskHeight();
        if(e.mask.empty()) {
            e.width = reference ? canvas.first : w;
            e.height = reference ? canvas.second : h;
            e.mask.assign(e.width * e.height, 255);
        }
        std::optional<Path> path;
        if(reference) path.emplace(*reference, *in[key]->transformation);
        for(std::size_t pixel = 0; pixel < e.mask.size(); ++pixel) {
            const std::size_t column = pixel % e.width, row = pixel / e.width;
            P cell{column + .5, row + .5};
            int& best = e.mask[pixel];
            if(reference) {
                const auto view = in[key]->transformation->getSize();
                const auto p = (*path)(cell);
                if(!p) continue;
                cell = {(*p)[0] * w / view.first, (*p)[1] * h / view.second};
                if(std::isnan(cell[0])) best = -1;
                if(std::min(std::abs(cell[0] - std::round(cell[0])), std::abs(cell[1] - std::round(cell[1]))) < 1e-3) best = -1;
            }
            if(best < 0 || !(cell[0] >= 0 && cell[1] >= 0 && cell[0] < w && cell[1] < h)) continue;
            const auto value = (*bytes)[static_cast<std::size_t>(cell[1]) * w + static_cast<std::size_t>(cell[0])];
            for(int n = 0; n < static_cast<int>(std::min<std::size_t>(e.items.size(), 255)); ++n) {
                const bool wins = best == 255 || better(e.items[n], e.items[best]) || (n < best && !better(e.items[best], e.items[n]));
                for(const auto& member : e.items[n].group)
                    if(value < 255 && member.key == key && member.index == value && wins) best = n;
            }
        }
    }
}

inline Expected model(const Round& in, const Config& c, const std::optional<View>& reference, const Masks& visible = {}) {
    Expected e;
    const auto decides = [&e](double value, double limit, bool exact) {
        if(!exact && value != limit) e.margin = std::min(e.margin, std::abs(value - limit));
    };
    const bool limits = c.minArea > 0 || c.minWidth > 0 || c.minHeight > 0 || c.regionOfInterest
                        || std::min({c.maxArea, c.maxWidth, c.maxHeight}) < std::numeric_limits<float>::max();
    const bool seen = std::any_of(visible.begin(), visible.end(), [](const auto& m) { return m != nullptr; });
    const bool within = c.suppressWithinInputs && c.overlapMode != Mode::OFF, geometry = reference || limits || seen || within;
    const auto canvas = reference ? reference->getSize() : in[0]->transformation ? in[0]->transformation->getSize() : std::pair<std::size_t, std::size_t>{};
    std::vector<Item> all;
    for(std::size_t key = 0; key < in.size(); ++key) {
        std::optional<Path> path;
        if(reference) path.emplace(*in[key]->transformation, *reference);
        for(std::size_t index = 0; index < in[key]->detections.size(); ++index) {
            Item i;
            i.key = key, i.index = index, i.source = in[key]->detections[index];
            const auto has = [&i](const std::vector<std::uint32_t>& labels) { return std::count(labels.begin(), labels.end(), i.source.label) > 0; };
            const float confidence = i.source.confidence;
            if((c.labelsToKeep && !has(*c.labelsToKeep)) || (c.labelsToReject && has(*c.labelsToReject))
               || (c.minConfidence != 0 && !(confidence >= c.minConfidence)) || (c.maxConfidence != 1 && !(confidence <= c.maxConfidence)))
                continue;
            if(geometry) i.box = pixelBox(i.source, in[key]->transformation->getSize());
            for(const double v : {i.box.x, i.box.y, i.box.w, i.box.h}) i.exact = i.exact && i.box.angle == 0 && v == std::round(v);
            if(reference) {
                i.exact = i.exact && path->same;
                Quad q = corners(i.box);
                const auto size = in[key]->transformation->getSize();
                for(const auto& p : q) {
                    const bool outside = p[0] < -.05 * size.first || p[0] > 1.05 * size.first || p[1] < -.05 * size.second || p[1] > 1.05 * size.second;
                    if(outside && !path->fromLens.empty()) e.margin = 0;
                }
                bool forward = true;
                for(auto& p : q) {
                    const auto mapped = (*path)(p);
                    forward = forward && mapped;
                    p = mapped.value_or(P{});
                }
                e.behind += !forward;
                if(!forward) continue;
                if(!path->same) i.box = tightest(q, e);
                const double area =
                    commonArea(i.box, {canvas.first / 2., canvas.second / 2., static_cast<double>(canvas.first), static_cast<double>(canvas.second)});
                decides(area, 0, i.exact);
                if(area <= 0) continue;
            }
            if(seen && visible[key]) i.share = visibleShare(i, *visible[key], e);
            if(i.share > 0) all.push_back(i);
            e.hidden += i.share == 0;
        }
    }
    std::vector<Item*> order;
    for(auto& i : all) order.push_back(&i);
    std::stable_sort(order.begin(), order.end(), [&](Item* a, Item* b) { return a->share != b->share ? a->share > b->share : better(*a, *b); });
    for(auto* a : order)
        for(auto* b : order) decides(10 * a->share, 10 * b->share, a->exact && b->exact);
    for(auto* leader : order) {
        if(!leader->free) continue;
        leader->group = {*leader};
        if(c.overlapMode == Mode::OFF || (in.size() == 1 && !within)) continue;
        const Item first = *leader;
        for(std::size_t key = 0; key < in.size(); ++key) {
            if(key == first.key && !within) continue;
            std::vector<std::pair<double, Item*>> same;
            for(auto* o : order) {
                if(o->key != key || !o->free || o == leader || !o->group.empty() || o->source.label != first.source.label) continue;
                const double common = commonArea(first.box, o->box), total = first.box.w * first.box.h + o->box.w * o->box.h - common,
                             iou = total > 0 ? common / total : 0;
                if(common > 0 && !(first.exact && o->exact)) e.margin = std::min(e.margin, 10 * std::abs(iou - wide(c.overlapIouThreshold)));
                if(static_cast<float>(iou) > c.overlapIouThreshold) same.emplace_back(iou, o);
            }
            std::stable_sort(same.begin(), same.end(), [&](const auto& a, const auto& b) {
                return a.first != b.first                                           ? a.first > b.first
                       : a.second->source.confidence != b.second->source.confidence ? better(*a.second, *b.second)
                                                                                    : a.second < b.second;
            });
            for(const auto& other : same)
                if(!within && maxCornerDistance(other.second->box, same[0].second->box) > 0) e.margin = std::min(e.margin, 10 * (same[0].first - other.first));
            if(!within && same.size() > 1) same.resize(1);
            for(auto& s : same) s.second->free = false, leader->group.push_back(*s.second), ++e.suppressed;
        }
        if(c.overlapMode == Mode::AVERAGE && leader->group.size() > 1) {
            const bool allZero = std::all_of(leader->group.begin(), leader->group.end(), [](const Item& i) { return i.source.confidence == 0; });
            double total = 0;
            Box mean;
            for(const auto& i : leader->group) {
                const double turns = (first.box.angle - i.box.angle) / 90, weight = (allZero ? 1 : static_cast<double>(i.source.confidence)) * i.share;
                e.margin = std::min(e.margin, std::abs(90 * std::abs(turns) - 45));
                const Box b = quarterTurns(i.box, std::round(turns));
                mean = {mean.x + weight * b.x, mean.y + weight * b.y, mean.w + weight * b.w, mean.h + weight * b.h, mean.angle + weight * b.angle};
                total += weight;
            }
            leader->box = standard({mean.x / total, mean.y / total, mean.w / total, mean.h / total, mean.angle / total});
            e.margin = std::min(e.margin, 45 - std::abs(leader->box.angle));
            leader->exact = false;
            ++e.averaged;
        }
        if(c.overlapMode == Mode::NMS) leader->group.resize(1);
    }
    for(const auto& i : all) {
        if(!i.free) continue;
        bool ok = true;
        const auto limit = [&](double value, double low, double high) {
            if(!i.exact) e.margin = std::min({e.margin, std::abs(value - low), std::abs(value - high)});
            ok = ok && value >= low && value <= high;
        };
        if(limits) {
            const double scale = i.exact || i.box.w + i.box.h == 0 ? 1 : i.box.w + i.box.h;
            limit(i.box.w * i.box.h / scale, wide(c.minArea) / scale, wide(c.maxArea) / scale);
            limit(i.box.w, wide(c.minWidth), wide(c.maxWidth));
            limit(i.box.h, wide(c.minHeight), wide(c.maxHeight));
            if(const auto& roi = c.regionOfInterest)
                for(const auto& p : corners(i.box)) limit(p[0], wide(roi->x), wide(roi->x + roi->width)), limit(p[1], wide(roi->y), wide(roi->y + roi->height));
        }
        e.refused += !ok;
        if(ok) e.items.push_back(i);
    }
    while(c.maxDetections && e.items.size() > *c.maxDetections) {
        auto worst = e.items.begin();
        for(auto i = e.items.begin(); i != e.items.end(); ++i)
            if(!better(*i, *worst)) worst = i;
        e.items.erase(worst);
    }
    if(c.sortByConfidence) std::stable_sort(e.items.begin(), e.items.end(), better);

    paint(in, reference, canvas, e);
    return e;
}

inline std::string key(std::size_t k) {
    return std::string(1, static_cast<char>('a' + k));
}
struct Filter {
    HostPipeline pipeline;
    std::shared_ptr<dai::node::ImgDetectionsFilter> node = pipeline.create<dai::node::ImgDetectionsFilter>();
    std::shared_ptr<dai::MessageQueue> out;
    Filter(std::size_t keys, const Config& c, const std::optional<View>& reference, const Masks& visible = {}) {
        node->setLogLevel(dai::LogLevel::ERR);
        *node->initialConfig = c;
        node->initialConfig->reference = reference;
        for(std::size_t k = 0; k < keys; ++k) node->inputs[key(k)].createInputQueue();
        for(std::size_t k = 0; k < visible.size(); ++k)
            if(visible[k]) node->inputSourceMasks[key(k)].createInputQueue();
        out = node->out.createOutputQueue(8, false);
        pipeline.start();
        setMasks(visible);
    }
    void setMasks(const Masks& visible) {
        for(std::size_t k = 0; k < visible.size(); ++k)
            if(visible[k]) node->inputSourceMasks[key(k)].send(visible[k]);
    }
    std::shared_ptr<dai::ImgDetections> operator()(const Round& in) {
        for(std::size_t k = 0; k < in.size(); ++k) node->inputs[key(k)].send(in[k]);
        bool timedOut = false;
        auto m = out->get<dai::ImgDetections>(std::chrono::seconds(20), timedOut);
        REQUIRE(m != nullptr);
        return m;
    }
};
struct Pool {
    std::map<std::string, std::unique_ptr<Filter>> filters;
    std::shared_ptr<dai::ImgDetections> operator()(const Round& in, Config c, const std::optional<View>& reference, const Masks& visible) {
        std::string shape = std::to_string(in.size()) + (reference ? "r" : "-");
        for(const auto& m : visible) shape += m ? "m" : "-";
        auto& filter = filters[shape];
        if(!filter) filter = std::make_unique<Filter>(in.size(), c, reference, visible);
        c.reference = reference;
        filter->node->inputConfig.send(std::make_shared<Config>(c));
        filter->setMasks(visible);
        return (*filter)(in);
    }
};
inline std::shared_ptr<dai::ImgDetections> filtered(const Round& in, const Config& c, const std::optional<View>& reference, const Masks& visible = {}) {
    return Filter(in.size(), c, reference, visible)(in);
}
inline std::string errorOf(const Round& in, const Config& c, const std::optional<View>& reference, const Masks& visible = {}) {
    struct Log {
        std::mutex mutex;
        std::string text;
    };
    const auto log = std::make_shared<Log>();
    const auto text = [&log] {
        std::lock_guard<std::mutex> lock(log->mutex);
        return log->text;
    };
    const int id = dai::addLogCallback([log](const dai::LogMessage& m) {
        std::lock_guard<std::mutex> lock(log->mutex);
        if(m.level >= dai::LogLevel::ERR) log->text += m.payload;
    });
    bool stopped = false;
    try {
        filtered(in, c, reference, visible);
    } catch(const dai::MessageQueue::QueueException&) {
        stopped = true;
    }
    if(stopped) soon([&] { return !text().empty(); });
    dai::removeLogCallback(id);
    return stopped ? text() : "";
}

inline std::vector<std::vector<std::uint8_t>> bytesOf(const Round& round) {
    std::vector<std::vector<std::uint8_t>> out;
    for(const auto& m : round) {
        out.push_back(dai::utility::serialize(*m));
        out.push_back(m->getMaskData().value_or(std::vector<std::uint8_t>{}));
    }
    return out;
}
inline Expected compare(Pool& pool, const Round& in, const Config& c, const std::optional<View>& reference, const Masks& visible, double tolerance) {
    auto e = model(in, c, reference, visible);
    if(e.margin < tolerance) return e;
    const auto before = bytesOf(in);
    const auto out = pool(in, c, reference, visible);
    REQUIRE(bytesOf(in) == before);
    REQUIRE(dai::utility::serialize(out->transformation) == dai::utility::serialize(reference ? reference : in[0]->transformation));
    std::vector<std::string> names, expectedNames;
    for(const auto& d : out->detections) names.push_back(d.labelName);
    for(const auto& i : e.items) expectedNames.push_back(i.source.labelName);
    REQUIRE(names == expectedNames);
    for(std::size_t n = 0; n < names.size(); ++n) {
        const auto &d = out->detections[n], &source = e.items[n].source;
        const bool averaged = c.overlapMode == Mode::AVERAGE && e.items[n].group.size() > 1;
        if(!reference && !averaged) {
            REQUIRE(dai::utility::serialize(d) == dai::utility::serialize(source));
            continue;
        }
        INFO("detection " << names[n]);
        const auto size = out->transformation->getSize();
        const double w = size.first, h = size.second;
        REQUIRE((d.label == source.label && d.confidence == source.confidence && d.boundingBox && d.boundingBox->isNormalized()));
        const auto& b = *d.boundingBox;
        REQUIRE((b.angle > -45.001f && b.angle < 45.001f));
        if(!averaged && e.items[n].box.angle == 45) REQUIRE(b.angle == 45);
        REQUIRE_THAT(
            maxCornerDistance({wide(b.center.x) * w, wide(b.center.y) * h, wide(b.size.width) * w, wide(b.size.height) * h, wide(b.angle)}, e.items[n].box),
            WithinAbs(0, tolerance));
        const auto outer = bounds(corners(e.items[n].box));
        REQUIRE_THAT(std::max({std::abs(wide(d.xmin) * w - outer[0]),
                               std::abs(wide(d.ymin) * h - outer[1]),
                               std::abs(wide(d.xmax) * w - outer[2]),
                               std::abs(wide(d.ymax) * h - outer[3])}),
                     WithinAbs(0, tolerance));
        const auto points = d.getKeypoints(), sent = source.getKeypoints();
        REQUIRE(points.size() == sent.size());
        for(std::size_t k = 0; k < points.size(); ++k) {
            const auto view = in[e.items[n].key]->transformation;
            const P p{static_cast<double>(sent[k].imageCoordinates.x) * view->getSize().first,
                      static_cast<double>(sent[k].imageCoordinates.y) * view->getSize().second};
            const auto mapped = reference ? Path(*view, *reference)(p) : p;
            if(mapped && std::isnan((*mapped)[0])) continue;
            REQUIRE(points[k].confidence == (mapped ? sent[k].confidence : 0));
            e.lost += !mapped;
            if(!mapped) REQUIRE((points[k].imageCoordinates.x == sent[k].imageCoordinates.x && points[k].imageCoordinates.y == sent[k].imageCoordinates.y));
            if(!mapped) continue;
            const double dx = wide(points[k].imageCoordinates.x) * w - (*mapped)[0], dy = wide(points[k].imageCoordinates.y) * h - (*mapped)[1];
            const double tangent = std::hypot((*mapped)[0], (*mapped)[1]) / 25;
            REQUIRE_THAT(std::hypot(dx, dy), WithinAbs(0, tolerance * (1 + tangent * tangent)));
        }
    }
    const auto mask = out->getMaskData();
    REQUIRE(mask.has_value() == (e.width > 0));
    if(!mask) return e;
    REQUIRE((out->getSegmentationMaskWidth() == e.width && out->getSegmentationMaskHeight() == e.height && mask->size() == e.mask.size()));
    for(std::size_t i = 0; i < mask->size(); ++i) {
        if(e.mask[i] < 0 || (*mask)[i] == e.mask[i]) continue;
        FAIL("mask pixel " << i % e.width << " " << i / e.width << " is " << static_cast<int>((*mask)[i]) << " and not " << e.mask[i]);
    }
    return e;
}
