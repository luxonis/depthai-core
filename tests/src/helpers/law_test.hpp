#pragma once
// Helpers for law tests: a rule that must hold for each input, checked with random inputs
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <depthai/depthai.hpp>
#include <opencv2/imgproc.hpp>
#include <random>
#include <thread>

using Catch::Matchers::WithinAbs;
using Mat3 = std::array<std::array<float, 3>, 3>;
using Mat4 = std::array<std::array<float, 4>, 4>;

// LAW_SEEDS=20 gives 20 times more inputs, LAW_SHIFT=1000 gives other inputs: a rule must hold for them too
inline unsigned fromEnvironment(const char* name, unsigned otherwise) {
    const char* text = std::getenv(name);
    return text ? static_cast<unsigned>(std::atoi(text)) : otherwise;
}
struct Rand {  // The same numbers on each compiler: std::uniform_*_distribution is not portable, std::mt19937 is
    std::mt19937 g;
    explicit Rand(unsigned seed) : g(seed + fromEnvironment("LAW_SHIFT", 0)) {}
    double real(double lo, double hi) {
        return lo + (hi - lo) * (g() / 4294967296.0);
    }
    int integer(int lo, int hi) {  // Closed interval
        return lo + static_cast<int>(g() % static_cast<unsigned>(hi - lo + 1));
    }
};

inline unsigned seeds(unsigned n) {
    const auto seed = GENERATE_COPY(range(0u, n * fromEnvironment("LAW_SEEDS", 1)));
    UNSCOPED_INFO("seed " << seed);
    return seed;
}

// For a state that gives no event: ends as soon as the condition is true. The limit is only for a red test
template <typename Condition>
bool soon(Condition condition, std::chrono::milliseconds limit = std::chrono::seconds(20)) {
    for(const auto end = std::chrono::steady_clock::now() + limit; !condition();) {
        if(std::chrono::steady_clock::now() > end) return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));  // hygiene: allow-sleep
    }
    return true;
}

inline float dist(dai::Point3f a, dai::Point3f b) {
    return std::hypot(a.x - b.x, a.y - b.y, a.z - b.z);
}
inline float dist(dai::Point2f a, dai::Point2f b) {
    return std::hypot(a.x - b.x, a.y - b.y);
}
inline double largest(std::initializer_list<double> errors) {  // A NaN is the result. std::max can ignore it
    double m = 0;
    for(const double e : errors) {
        if(std::isnan(e)) return e;
        m = std::max(m, e);
    }
    return m;
}
template <size_t N>
double maxDiff(const std::array<std::array<float, N>, N>& a, const std::array<std::array<float, N>, N>& b) {
    double m = 0;
    for(size_t i = 0; i < N * N; ++i) m = largest({m, std::abs(a[i / N][i % N] - b[i / N][i % N])});
    return m;
}

inline cv::Mat randomImage(Rand& r, int w, int h, int type = CV_8UC1) {  // Each pixel is different: no error can hide
    cv::Mat m(h, w, type);
    cv::RNG rng(r.g());
    rng.fill(m, cv::RNG::UNIFORM, 0, 256);
    return m;
}
inline double maxAbs(const cv::Mat& a, const cv::Mat& b) {
    return cv::norm(a, b, cv::NORM_INF);
}
inline std::shared_ptr<dai::ImgFrame> frameOf(const cv::Mat& m, dai::ImgFrame::Type type = dai::ImgFrame::Type::GRAY8) {
    auto f = std::make_shared<dai::ImgFrame>();
    f->setCvFrame(m, type);
    f->transformation = dai::ImgTransformation(m.cols, m.rows);
    return f;
}

inline std::shared_ptr<dai::Buffer> numbered(int64_t n) {
    auto b = std::make_shared<dai::Buffer>();
    b->setSequenceNum(n);
    return b;
}
inline std::vector<int64_t> drain(dai::MessageQueue& q) {
    std::vector<int64_t> ids;
    while(auto m = q.tryGet<dai::Buffer>()) ids.push_back(m->getSequenceNum());
    return ids;
}

struct HostPipeline : dai::Pipeline {  // Its threads end before the release: a node thread that releases the pipeline last would end the process
    HostPipeline() : Pipeline(false) {}
    ~HostPipeline() {
        stop();
        wait();
    }
};
