#include "imgproc/Estimate.hpp"

#include <array>
#include <catch2/catch_all.hpp>
#include <exception>

#include "golden.hpp"

namespace {

namespace ip = dai::imgproc;
using golden::Result;
using golden::Rng;

template <typename T>
void put(Result& r, const T& v) {
    r.add(&v, sizeof v);
}

enum class Kind : int { Panorama, NoKeypoints, FewMatches, Collinear, SamePoint, SameView, Unrelated, Random, TinyImage, Boundary };

struct Params {
    Kind kind = Kind::Panorama;
    int images = 3, width = 640, height = 480, points = 400, outliers = 20, noise = 32, step = 120, conf = 100;
    bool wave = true;
    std::uint64_t seed = 1;
};

struct Scene {
    std::vector<ip::ImageFeatures> features;
    std::vector<std::vector<ip::Match>> raw;
};

double unit(Rng& g) {
    return static_cast<double>(g.next() >> 40) / 16777216.0;
}

std::array<double, 9> cayley(double x, double y, double z) {
    const double n = 1.0 + x * x + y * y + z * z, c = 1.0 - x * x - y * y - z * z;
    return {(c + 2 * x * x) / n,
            (2 * x * y - 2 * z) / n,
            (2 * x * z + 2 * y) / n,
            (2 * x * y + 2 * z) / n,
            (c + 2 * y * y) / n,
            (2 * y * z - 2 * x) / n,
            (2 * x * z - 2 * y) / n,
            (2 * y * z + 2 * x) / n,
            (c + 2 * z * z) / n};
}

template <typename T>
void shuffle(std::vector<T>& v, Rng& g) {
    for(std::size_t i = v.size(); i > 1; --i) std::swap(v[i - 1], v[static_cast<std::size_t>(g.next() % i)]);
}

Scene boundaryScene(const Params& p) {
    Scene s;
    const int cols = std::max(1, (p.width - 20) / 9), rows = std::max(1, (p.height - 20) / 9);
    const int count = std::max(8, std::min(p.points, cols * rows)), shifted = std::max(1, count * std::min(p.outliers, 40) / 100);
    s.features.resize(static_cast<std::size_t>(p.images));
    for(int i = 0; i < p.images; ++i) {
        auto& f = s.features[static_cast<std::size_t>(i)];
        f.imageSize = {p.width, p.height};
        for(int k = 0; k < count; ++k) {
            ip::KeyPoint kp;
            kp.x = static_cast<float>(10 + 9 * (k % cols) + (i > 0 && k >= count - shifted ? 3 : 0));
            const int row = k / cols;
            kp.y = static_cast<float>(10 + 9 * row);
            f.keypoints.push_back(kp);
        }
    }
    for(std::size_t pr = 0; pr < ip::nearPairs(s.features).size(); ++pr) {
        std::vector<ip::Match> m;
        for(int k = 0; k < count; ++k) m.push_back({k, k});
        s.raw.push_back(std::move(m));
    }
    return s;
}

Scene makeScene(const Params& p) {
    if(p.kind == Kind::Boundary) return boundaryScene(p);
    Rng g(p.seed * 7919 + static_cast<std::uint64_t>(p.kind) * 104729 + 2);
    const int n = p.images;
    const double f = p.width * (0.8 + 0.7 * unit(g));
    std::vector<std::array<double, 9>> rot;
    for(int i = 0; i < n; ++i) {
        const double yaw = p.kind == Kind::SameView ? 0.0 : (i - (n - 1) * 0.5) * p.step / 1000.0 * (0.8 + 0.4 * unit(g));
        const double pitch = (unit(g) - 0.5) * 0.04;
        const double roll = (unit(g) - 0.5) * 0.04;
        rot.push_back(cayley(pitch, yaw, roll));
    }
    std::vector<std::array<double, 3>> world(static_cast<std::size_t>(p.points));
    for(auto& w : world) {
        const double x = (unit(g) - 0.5) * 3.0;
        const double y = (unit(g) - 0.5) * 1.5;
        w = {x, y, 0.6 + unit(g)};
    }
    Scene s;
    s.features.resize(static_cast<std::size_t>(n));
    std::vector<std::vector<int>> seen(static_cast<std::size_t>(n), std::vector<int>(world.size(), -1));
    for(int i = 0; i < n; ++i) {
        auto& feat = s.features[static_cast<std::size_t>(i)];
        feat.imageSize = {p.width, p.height};
        if(p.kind == Kind::NoKeypoints && i == n - 1) continue;
        const auto& r = rot[static_cast<std::size_t>(i)];
        std::vector<std::pair<int, ip::KeyPoint>> kps;
        const bool unrelated = p.kind == Kind::Unrelated && i == n - 1;
        for(std::size_t w = 0; w < world.size(); ++w) {
            const auto& q = world[w];
            const double cx = r[0] * q[0] + r[1] * q[1] + r[2] * q[2], cy = r[3] * q[0] + r[4] * q[1] + r[5] * q[2],
                         cz = r[6] * q[0] + r[7] * q[1] + r[8] * q[2];
            if(cz < 0.1 || g.below(10) == 0 || unrelated) continue;
            double u = f * cx / cz + p.width * 0.5, v = f * cy / cz + p.height * 0.5;
            if(p.kind == Kind::Collinear) v = p.height * 0.5;
            if(p.kind == Kind::SamePoint) u = p.width * 0.5, v = p.height * 0.5;
            u += (unit(g) - 0.5) * p.noise / 64.0;
            v += (unit(g) - 0.5) * p.noise / 64.0;
            if(u < 0 || v < 0 || u >= p.width || v >= p.height) continue;
            ip::KeyPoint k;
            k.x = static_cast<float>(u);
            k.y = static_cast<float>(v);
            kps.push_back({static_cast<int>(w), k});
        }
        const int clutter = p.points / 8 + (unrelated ? p.points / 2 : 0);
        for(int c = 0; c < clutter; ++c) {
            ip::KeyPoint k;
            k.x = static_cast<float>(unit(g) * p.width);
            k.y = static_cast<float>(unit(g) * p.height);
            kps.push_back({-1, k});
        }
        shuffle(kps, g);
        for(std::size_t k = 0; k < kps.size(); ++k) {
            feat.keypoints.push_back(kps[k].second);
            if(kps[k].first >= 0) seen[static_cast<std::size_t>(i)][static_cast<std::size_t>(kps[k].first)] = static_cast<int>(k);
        }
    }
    for(const auto& pr : ip::nearPairs(s.features)) {
        const auto a = static_cast<std::size_t>(pr.first), b = static_cast<std::size_t>(pr.second);
        std::vector<ip::Match> m;
        for(std::size_t w = 0; w < world.size(); ++w) {
            if(seen[a][w] < 0 || seen[b][w] < 0 || g.below(10) == 0) continue;
            m.push_back({seen[a][w], seen[b][w]});
            g.below(64);
        }
        if(p.kind == Kind::Random) m.clear();
        const int bad = static_cast<int>(m.size()) * p.outliers / 100 + (p.kind == Kind::Random ? 4 + g.below(60) : 0);
        const int na = static_cast<int>(s.features[a].keypoints.size()), nb = static_cast<int>(s.features[b].keypoints.size());
        for(int k = 0; k < bad; ++k) {
            const int query = g.below(na), train = g.below(nb);
            g.below(64);
            m.push_back({query, train});
        }
        shuffle(m, g);
        if(p.kind == Kind::FewMatches) m.resize(std::min(m.size(), static_cast<std::size_t>(g.below(9))));
        s.raw.push_back(std::move(m));
    }
    return s;
}

golden::Case transform(std::string name, const Params& p) {
    return {"estimate/transform/" + name, [p] {
                const Scene s = makeScene(p);
                ip::EstimateConfig config;
                config.panoConfidenceThreshold = p.conf / 100.0;
                config.waveCorrectHorizontal = p.wave;
                Result r;
                try {
                    const auto e = ip::estimateTransform(s.features, s.raw, config);
                    put(r, static_cast<int>(e.status));
                    for(int i : e.component) put(r, i);
                    if(e.status == ip::EstimateStatus::Ok) {
                        for(const auto& c : e.cameras) {
                            for(double v : {c.focal, c.aspect, c.ppx, c.ppy}) put(r, v);
                            for(double v : c.R.values()) put(r, static_cast<float>(v));
                            for(double v : c.t) put(r, v);
                        }
                    }
                    put(r, e.score);
                } catch(const std::exception&) {
                    r = {};
                    r.add("exception", 10);
                }
                return r;
            }};
}

Params params(Kind kind, int images, int width, int height, int points, int outliers, bool wave, int conf, std::uint64_t seed) {
    Params p;
    p.kind = kind;
    p.images = images;
    p.width = width;
    p.height = height;
    p.points = points;
    p.outliers = outliers;
    p.wave = wave;
    p.conf = conf;
    p.seed = seed;
    return p;
}

}  // namespace

TEST_CASE("estimate: the work scale equals the recorded OpenCV 4.11 hashes", "[imgproc][estimate]") {
    std::vector<golden::Case> cases;
    for(const auto& size : {ip::Size{640, 480}, ip::Size{1001, 600}, ip::Size{3840, 2160}, ip::Size{1, 1}, ip::Size{7, 99999}})
        cases.push_back({"estimate/scales/" + std::to_string(size.width) + "x" + std::to_string(size.height), [size] {
                             Result r;
                             put(r, ip::registrationScales(size, ip::EstimateConfig{}).workScale);
                             return r;
                         }});
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/estimate.tsv"), Catch::Matchers::IsEmpty());
}

TEST_CASE("estimate: warpedImageScale is the median focal length", "[imgproc][estimate]") {
    std::vector<ip::CameraParams> cameras(4);
    for(std::size_t i = 0; i < cameras.size(); ++i) cameras[i].focal = std::array<double, 4>{700.0, 500.0, 900.0, 600.0}[i];
    REQUIRE(ip::warpedImageScale(cameras) == 650.0f);
    cameras.pop_back();
    REQUIRE(ip::warpedImageScale(cameras) == 700.0f);
}

#ifdef GOLDEN_GLIBC_MATH
TEST_CASE("estimate: estimateTransform equals the recorded OpenCV 4.11 hashes (glibc pow, log, sin, cos, acos, exp)", "[imgproc][estimate]") {
    const std::vector<golden::Case> cases{
        transform("panorama-n2", params(Kind::Panorama, 2, 640, 480, 150, 10, true, 100, 1)),
        transform("panorama-n4-nowave", params(Kind::Panorama, 4, 1000, 600, 400, 40, false, 100, 2)),
        transform("panorama-n5-conf50", params(Kind::Panorama, 5, 320, 180, 650, 70, true, 50, 3)),
        transform("panorama-n3-conf0", params(Kind::Panorama, 3, 640, 480, 200, 20, true, 0, 11)),
        transform("no-keypoints-n3", params(Kind::NoKeypoints, 3, 640, 480, 300, 20, true, 100, 4)),
        transform("few-matches-n3", params(Kind::FewMatches, 3, 640, 480, 300, 20, true, 100, 5)),
        transform("collinear-n3", params(Kind::Collinear, 3, 640, 480, 150, 10, true, 100, 6)),
        transform("same-point-n3", params(Kind::SamePoint, 3, 640, 480, 150, 10, true, 100, 7)),
        transform("same-view-n3", params(Kind::SameView, 3, 640, 480, 300, 20, true, 100, 8)),
        transform("unrelated-n4", params(Kind::Unrelated, 4, 640, 480, 300, 20, true, 100, 9)),
        transform("random-n3", params(Kind::Random, 3, 640, 480, 150, 10, true, 100, 10)),
        transform("tiny-n3", params(Kind::TinyImage, 3, 3, 2, 150, 10, true, 100, 12)),
        transform("boundary-n3", params(Kind::Boundary, 3, 330, 200, 300, 35, true, 100, 13)),
        transform("panorama-n26",
                  [] {
                      auto p = params(Kind::Panorama, 26, 320, 240, 400, 20, true, 100, 27);
                      p.step = 30;
                      return p;
                  }()),
    };
    CHECK_THAT(golden::failures(cases, DAI_IMGPROC_TEST_DATA_DIR "/estimate_libm.tsv"), Catch::Matchers::IsEmpty());
}
#endif
