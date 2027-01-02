#pragma once
#include <limits>
#include <optional>

#include "../../../helpers/law_test.hpp"

using dai::node::Stitching;
using V3 = cv::Vec3d;
using M3 = cv::Matx33d;
using Frames = std::vector<std::shared_ptr<dai::ImgFrame>>;
using Model = dai::CameraModel;
using Seam = Stitching::SeamFinder;

struct Session {
    HostPipeline pipeline;
    std::shared_ptr<Stitching> node;
    std::vector<std::shared_ptr<dai::InputQueue>> in;
    std::shared_ptr<dai::MessageQueue> out;
    Session(size_t inputs, const std::function<void(Stitching&)>& setup) : node(pipeline.create<Stitching>()->build(inputs)) {
        setup(*node);
        for(size_t i = 0; i < inputs; ++i) in.push_back(node->inputs["input" + std::to_string(i)].createInputQueue());
        out = node->out.createOutputQueue();
        pipeline.start();
    }
    void send(const Frames& frames, int64_t number) {
        for(size_t i = 0; i < in.size(); ++i) {
            auto f = std::make_shared<dai::ImgFrame>(*frames[i]);
            f->setSequenceNum(number);
            f->setTimestamp(std::chrono::steady_clock::time_point(std::chrono::seconds(number + 1)));
            in[i]->send(f);
        }
    }
    std::shared_ptr<dai::ImgFrame> get() {
        bool timedOut = false;
        auto f = out->get<dai::ImgFrame>(std::chrono::seconds(20), timedOut);
        REQUIRE(f != nullptr);
        return f;
    }
};

inline M3 rotation(const V3& axisAngle) {
    M3 r;
    cv::Rodrigues(axisAngle, r);
    return r;
}
inline M3 rotationOf(Rand& r, double lo, double hi, int axis) {
    V3 a;
    a[axis] = r.real(lo, hi);
    return rotation(a);
}
inline V3 randomPoint(Rand& r, const V3& half) {
    V3 p;
    for(int i = 0; i < 3; ++i) p[i] = r.real(-half[i], half[i]);
    return p;
}

struct Cam {
    M3 rot;
    V3 c;
    double fx, fy, cx, cy;
    std::vector<float> k;
    int w = 320, h = 240, pad = 0;
    dai::CameraBoardSocket socket = dai::CameraBoardSocket::CAM_B;
    std::string device = "rig";
    cv::Vec2d distort(double x, double y) const {
        if(k.empty()) return {x, y};
        const double k1 = static_cast<double>(k[0]), k2 = static_cast<double>(k[1]), p1 = static_cast<double>(k[2]);
        const double p2 = static_cast<double>(k[3]), k3 = static_cast<double>(k[4]);
        const double r2 = x * x + y * y, g = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
        return {x * g + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * g + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y};
    }
    V3 ray(double u, double v) const {
        const double xd = (u - cx) / fx, yd = (v - cy) / fy;
        double x = xd, y = yd;
        for(int i = 0; i < (k.empty() ? 0 : 30); ++i) {
            const auto e = distort(x, y);
            if(std::abs(xd - e[0]) + std::abs(yd - e[1]) < 1e-13) break;
            x += xd - e[0], y += yd - e[1];
        }
        return rot * V3(x, y, 1);
    }
    dai::ImgTransformation transformation() const {
        Mat4 pose{};
        for(int i = 0; i < 9; ++i) pose[i / 3][i % 3] = static_cast<float>(rot(i / 3, i % 3));
        for(int i = 0; i < 3; ++i) pose[i][3] = static_cast<float>(c[i]);
        pose[3][3] = 1;
        dai::Extrinsics e(pose, socket);
        e.toDeviceId = device;
        const Mat3 intrinsics = {{{static_cast<float>(fx), 0, static_cast<float>(cx)}, {0, static_cast<float>(fy), static_cast<float>(cy)}, {0, 0, 1}}};
        return dai::ImgTransformation(static_cast<size_t>(w), static_cast<size_t>(h), intrinsics, Model::Perspective, k, e).addPadding(pad, pad, pad, pad);
    }
};

enum Kind { SKY, PLANE, GROUND };
struct World {
    Kind kind;
    std::vector<Cam> cams;
    V3 point, up;
    double range = 400, incidence = 5;
    double seamBand = 0;
    V3 eye() const {
        V3 e;
        for(const auto& c : cams) e += c.c;
        return e / static_cast<double>(cams.size());
    }
    std::optional<V3> hit(const V3& o, const V3& d) const {
        if(kind == SKY) return o + 1e8 * d / cv::norm(d);
        const double down = -up.dot(d), toPlane = down > 0 ? up.dot(o - point) / down : std::numeric_limits<double>::infinity();
        if(kind == PLANE) return down > 0 ? std::optional<V3>(o + toPlane * d) : std::nullopt;
        const V3 flat = d + down * up, from = o - eye() - up.dot(o - eye()) * up;
        const double a = flat.dot(flat), b = flat.dot(from), q = from.dot(from) - range * range;
        return o + std::min(toPlane, (-b + std::sqrt(b * b - a * q)) / a) * d;
    }
    cv::Vec3b colour(const V3& p, int tag) const {
        const V3 d = cv::normalize(p - eye());
        const auto wave = [&](const V3& a) { return static_cast<uint8_t>(std::lround(130 + 90 * std::sin(9 * a.dot(d)))); };
        return {wave({0.8, 0.0, 0.6}), wave({0.0, 1.0, 0.0}), static_cast<uint8_t>(40 * tag + 40)};
    }
    int sees(const Cam& c, const V3& p) const {
        static constexpr double remapReach = 0.55, paddedReach = 2, seamCell = 5.4, limitBand = 300;
        const V3 v = p - c.c, q = c.rot.t() * v;
        if(q[2] <= 0) return -1;
        const auto e = c.distort(q[0] / q[2], q[1] / q[2]);
        const double x = c.fx * e[0] + c.cx, y = c.fy * e[1] + c.cy;
        const bool lensHasNoPixel = !c.k.empty() && cv::norm(v / cv::norm(v) - cv::normalize(c.ray(x, y))) > 1e-3;
        if(lensHasNoPixel) return -1;
        const double side = std::min(x, c.w - 1 - x), top = std::min(y, c.h - 1 - y);
        double inside = std::min(side, top) / (c.pad ? paddedReach : remapReach);
        if(inside >= 1 && (std::max(side, top) < seamCell || std::min(side, top) < seamBand)) return 0;
        if(kind == PLANE) {
            const double n = cv::norm(v), sine = std::abs(up.dot(v)) / n, limit = std::sin(incidence * CV_PI / 180);
            inside = std::min({inside, limitBand * (range / n - 1), limit > 0 ? limitBand * (sine / limit - 1) : 1e9});
        }
        return inside >= 1 ? 1 : inside <= -1 ? -1 : 0;
    }
    Frames frames() const {
        Frames all;
        for(size_t i = 0; i < cams.size(); ++i) {
            cv::Mat m(cams[i].h, cams[i].w, CV_8UC3, cv::Scalar::all(0));
            for(int y = 0; y < m.rows; ++y)
                for(int x = 0; x < m.cols; ++x)
                    if(const auto p = hit(cams[i].c, cams[i].ray(x, y))) m.at<cv::Vec3b>(y, x) = colour(*p, static_cast<int>(i));
            cv::copyMakeBorder(m, m, cams[i].pad, cams[i].pad, cams[i].pad, cams[i].pad, cv::BORDER_CONSTANT, cv::Scalar(255, 0, 0));
            all.push_back(frameOf(m, dai::ImgFrame::Type::BGR888i));
            all.back()->transformation = cams[i].transformation();
        }
        return all;
    }
};

struct View {
    M3 rot;
    V3 c;
    double fx, fy, cx, cy;
    Model model;
    explicit View(const dai::ImgTransformation& t) : model(t.getDistortionModel()) {
        const auto pose = t.getExtrinsics().getTransformationMatrix(false, dai::LengthUnit::CENTIMETER);
        const auto intrinsics = t.getIntrinsicMatrix();
        for(int i = 0; i < 9; ++i) rot(i / 3, i % 3) = static_cast<double>(pose[i / 3][i % 3]);
        for(int i = 0; i < 3; ++i) c[i] = static_cast<double>(pose[i][3]);
        fx = static_cast<double>(intrinsics[0][0]), fy = static_cast<double>(intrinsics[1][1]);
        cx = static_cast<double>(intrinsics[0][2]), cy = static_cast<double>(intrinsics[1][2]);
    }
    V3 ray(double u, double v) const {
        const double a = (u - cx) / fx, b = (v - cy) / fy;
        if(model == Model::Cylindrical) return rot * V3(std::sin(a), b, std::cos(a));
        if(model == Model::Equirectangular) return rot * V3(std::cos(b) * std::sin(a), std::sin(b), std::cos(b) * std::cos(a));
        return rot * V3(a, b, 1);
    }
    cv::Point2d pixel(const V3& p) const {
        const V3 d = rot.t() * (p - c);
        const double turn = std::atan2(d[0], d[2]), flat = std::hypot(d[0], d[2]);
        if(model == Model::Cylindrical) return {fx * turn + cx, fy * d[1] / flat + cy};
        if(model == Model::Equirectangular) return {fx * turn + cx, fy * std::atan2(d[1], flat) + cy};
        return {fx * d[0] / d[2] + cx, fy * d[1] / d[2] + cy};
    }
};

inline World randomWorld(Rand& r, Kind kind, double spread, double tilt, int width = 240) {
    World w;
    w.kind = kind;
    const double deg = CV_PI / 180, pitch = kind == SKY ? 0 : -33;
    const V3 axisAngle = randomPoint(r, V3::all(tilt));
    const M3 origin = rotation(axisAngle);
    const V3 shift = randomPoint(r, V3::all(50));
    const int n = r.integer(2, 4);
    for(int i = 0; i < n; ++i) {
        const double yaw = -spread + 2 * spread * i / (n - 1) + r.real(-5, 5);
        const M3 tilted = rotationOf(r, (pitch - 8) * deg, (pitch + 8) * deg, 0);
        const M3 rolled = rotationOf(r, -25 * deg, 25 * deg, 2);
        Cam c;
        c.rot = origin * rotation({0, yaw * deg, 0}) * tilted * rolled;
        c.c = origin * randomPoint(r, {35, 20, 35}) + shift;
        const double scale = width / 240.0;
        c.w = width, c.h = width * 3 / 4;
        c.fx = scale * r.real(190, 285), c.fy = c.fx * r.real(0.9, 1.1);
        c.cx = scale * r.real(105, 135), c.cy = scale * r.real(75, 105);
        w.cams.push_back(c);
    }
    V3 onPlane = randomPoint(r, {90, 0, 90});
    onPlane[1] = 100;
    w.point = origin * onPlane + shift;
    w.up = origin * V3(0, -1, 0);
    return w;
}
inline dai::Point3f pointOf(const V3& p) {
    return {static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])};
}
inline void setPlane(Stitching& n, const World& w, dai::LengthUnit unit = dai::LengthUnit::CENTIMETER, double length = 1) {
    n.setPlane(pointOf(w.point * static_cast<double>(dai::getDistanceUnitScale(unit, dai::LengthUnit::CENTIMETER))), pointOf(w.up * length), unit);
}

struct Sample {
    cv::Vec3b got, want;
    unsigned seeing;
};
using Gains = std::vector<std::array<double, 2>>;
inline Gains cameraGains(const std::vector<Sample>& samples, size_t cameras, bool copied) {
    Gains gains(cameras, {1, 1});
    if(copied) return gains;
    static constexpr int fewestSamples = 50;
    std::vector<std::array<double, 4>> fit(cameras);
    std::vector<int> count(cameras);
    for(const auto& s : samples)
        for(size_t i = 0; i < cameras; ++i)
            if(s.seeing == 1u << i) {
                ++count[i];
                for(size_t c = 0; c < 2; ++c) {
                    const double got = s.got[static_cast<int>(c)], want = s.want[static_cast<int>(c)];
                    fit[i][2 * c] += got * want;
                    fit[i][2 * c + 1] += want * want;
                }
            }
    for(size_t i = 0; i < cameras; ++i)
        for(size_t c = 0; c < 2; ++c) gains[i][c] = count[i] >= fewestSamples ? fit[i][2 * c] / fit[i][2 * c + 1] : std::numeric_limits<double>::quiet_NaN();
    return gains;
}
inline double outsideGains(const Sample& s, const Gains& gains) {
    double error = 0;
    for(size_t c = 0; c < 2; ++c) {
        double low = std::numeric_limits<double>::infinity(), high = -low;
        bool unknown = false;
        for(size_t i = 0; i < gains.size(); ++i) {
            if(!(s.seeing & (1u << i))) continue;
            unknown |= std::isnan(gains[i][c]);
            if(!std::isnan(gains[i][c])) low = std::min(low, gains[i][c]), high = std::max(high, gains[i][c]);
        }
        if(unknown)
            for(const auto& g : gains)
                if(!std::isnan(g[c])) low = std::min(low, g[c]), high = std::max(high, g[c]);
        if(low > high) low = high = 1;
        const double got = s.got[static_cast<int>(c)], want = s.want[static_cast<int>(c)];
        error = std::max({error, low * want - got, got - high * want});
    }
    return error;
}
struct EdgeSample {
    cv::Vec3b got, want;
    int tag;
};
inline void checkPixels(const World& world, dai::ImgFrame& out, bool copied, bool blended = false, int step = 2) {
    static constexpr double levels = 3, gainLimit = 0.25, tagGain = 0.15, seamCells = 2, seamMegapixels = 0.1;
    static constexpr double meanLevels = 0.97;
    const View view(out.transformation);
    const cv::Mat m = out.getCvFrame();
    World w = world;
    double largestFocal = 0;
    for(const auto& c : w.cams) largestFocal = std::max(largestFocal, c.fx);
    if(blended) w.seamBand = seamCells / std::min(1.0, std::sqrt(seamMegapixels * 1e6 / static_cast<double>(m.total()))) * largestFocal / view.fx;
    const auto intrinsics = out.transformation.getIntrinsicMatrix();
    CHECK((intrinsics[0][1] == 0 && intrinsics[1][0] == 0 && intrinsics[2] == std::array<float, 3>{0, 0, 1}));
    int black = 0, wrongBlack = 0, wrongColour = 0, wrongInput = 0, mixed = 0, onWall = 0, wrongEdge = 0;
    std::vector<Sample> samples;
    std::vector<EdgeSample> edges;
    for(int y = 0; y < m.rows; y += step) {
        const bool lastRowAtPole = view.model == Model::Equirectangular && std::abs(y - view.cy) + 1 > CV_PI / 2 * view.fy;
        if(lastRowAtPole || y == m.rows - 1) continue;
        const int wrap = view.model == Model::Perspective   ? 0
                         : view.model == Model::Cylindrical ? 2
                                                            : static_cast<int>(std::min(1 / std::abs(std::cos((y - view.cy) / view.fy)), 1e4)) + 2;
        for(int x = wrap + y / step % step; x < m.cols - std::max(wrap, 1); x += step) {
            const auto p = w.hit(view.c, view.ray(x, y));
            int first = -1, last = -1, edgeTag = 0;
            unsigned seeing = 0;
            bool unsure = false, padding = false;
            for(size_t i = 0; p && i < w.cams.size(); ++i) {
                const int s = w.sees(w.cams[i], *p);
                if(s > 0) last = static_cast<int>(i), first = first < 0 ? last : first, seeing |= 1u << i;
                if(s >= 0 || !copied) edgeTag = std::max(edgeTag, static_cast<int>(w.colour(*p, static_cast<int>(i))[2]));
                padding |= s == 0 && w.cams[i].pad;
                if(s == 0 || (s > 0 && copied)) unsure = s == 0;
            }
            const auto& got = m.at<cv::Vec3b>(y, x);
            if(last < 0 && !unsure) ++black, wrongBlack += got != cv::Vec3b(0, 0, 0);
            if(padding || (last < 0 && !unsure)) continue;
            if(last < 0 || (copied && unsure)) {
                edges.push_back({got, w.colour(*p, 0), edgeTag});
                continue;
            }
            const auto want = w.colour(*p, last);
            samples.push_back({got, want, seeing});
            onWall += w.kind == GROUND && w.up.dot(*p - w.point) > 1e-3 * w.range;
            wrongInput += copied && got[2] != want[2];
            const double firstTag = w.colour(*p, first)[2], lastTag = want[2];
            mixed += got[2] > firstTag * (1 + tagGain) + levels && got[2] < lastTag * (1 - tagGain) - levels;
        }
    }
    const auto gains = cameraGains(samples, w.cams.size(), copied);
    double highestGain = 1, largestGainChange = 0;
    for(const auto& g : gains)
        for(const double channel : g)
            if(!std::isnan(channel)) largestGainChange = std::max(largestGainChange, std::abs(channel - 1)), highestGain = std::max(highestGain, channel);
    double sum = 0;
    for(const auto& s : samples) {
        const double error = outsideGains(s, gains);
        sum += error, wrongColour += error > levels;
    }
    for(const auto& e : edges) {
        const bool brighter = e.got[0] > e.want[0] * highestGain + levels || e.got[1] > e.want[1] * highestGain + levels;
        wrongEdge += brighter || e.got[2] > e.tag * (copied ? 1 : 1 + gainLimit) + levels;
    }
    CHECK(samples.size() > 400);
    CHECK(black > 0);
    CHECK(wrongBlack == 0);
    CHECK(largestGainChange < gainLimit);
    CHECK(wrongColour == 0);
    CHECK(wrongEdge == 0);
    CHECK(wrongInput == 0);
    CHECK(sum / static_cast<double>(samples.size()) < meanLevels);
    if(blended) CHECK(mixed > 0);
    if(w.kind == GROUND) CHECK(onWall > 0);
}
inline std::shared_ptr<dai::ImgFrame> stitch(Session& s, const World& w) {
    const auto frames = w.frames();
    std::vector<cv::Mat> before;
    for(const auto& f : frames) before.push_back(f->getCvFrame().clone());
    s.send(frames, 7);
    const auto out = s.get();
    CHECK(out->getSequenceNum() == 7);
    CHECK(out->getType() == dai::ImgFrame::Type::BGR888i);
    for(size_t i = 0; i < frames.size(); ++i) CHECK(maxAbs(frames[i]->getCvFrame(), before[i]) == 0);
    return out;
}
inline int cutPoints(const World& w, dai::ImgFrame& out) {
    const View view(out.transformation);
    int cut = 0;
    for(const auto& c : w.cams)
        for(int y = 0; y < c.h; y += 3)
            for(int x = 0; x < c.w; x += 3) {
                const auto p = w.hit(c.c, c.ray(x, y));
                if(!p || (w.kind == PLANE && w.sees(c, *p) < 1)) continue;
                const auto q = view.pixel(*p);
                const double radii = std::max(view.model == Model::Perspective ? std::abs(q.x - view.cx) / view.fx : 0, std::abs(q.y - view.cy) / view.fy);
                const bool beyondFlatGroundPanorama = w.kind == GROUND && view.model != Model::Equirectangular && radii > 3.1;
                if(beyondFlatGroundPanorama) continue;
                const double turn = view.model == Model::Perspective ? 0 : 2 * CV_PI * view.fx;
                const double inputPixelOnSphere = view.model == Model::Equirectangular ? std::min(1 / std::abs(std::cos((q.y - view.cy) / view.fy)), 1e4) : 0;
                const double margin = 2 + inputPixelOnSphere;
                const cv::Rect2d inside(-margin, -2, out.getWidth() - 1 + 2 * margin, out.getHeight() + 3);
                cut += !inside.contains(q) && !inside.contains(q - cv::Point2d(turn, 0)) && !inside.contains(q + cv::Point2d(turn, 0));
            }
    return cut;
}
inline bool same(const V3& a, const V3& b) {
    return cv::norm(a - b) < 1e-3;
}
inline World twoCameras(Kind kind, double yaw0, double yaw1, double pitch) {
    World w{kind, {}, {0, 100, 0}, {0, -1, 0}, 1000, 5};
    for(double yaw : {yaw0, yaw1})
        w.cams.push_back({rotation({0, yaw * CV_PI / 180, 0}) * rotation({pitch * CV_PI / 180, 0, 0}), {}, 250, 250, 159.5, 119.5, {}});
    return w;
}
