#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <opencv2/core/hal/intrin.hpp>
#include <opencv2/imgproc.hpp>

namespace dai {
namespace detail {
namespace median5 {

using Vec = cv::v_uint16x8;
constexpr int LANES = 8;
constexpr int RADIUS = 2;
constexpr int VECTORS_PER_STRIP = 16;

template <int A, int B, int... REST, size_t N>
CV_ALWAYS_INLINE void sortPairs(std::array<Vec, N>& v) {
    const Vec low = cv::v_min(v[A], v[B]);
    v[B] = cv::v_max(v[A], v[B]);
    v[A] = low;
    if constexpr(sizeof...(REST) > 0) sortPairs<REST...>(v);
}

using Sorted5 = std::array<Vec, 5>;
using Sorted10 = std::array<Vec, 10>;

CV_ALWAYS_INLINE Sorted5 sortNeighbours(const cv::Mat& padded, int y, int x) {
    const uint16_t* pixel = padded.ptr<uint16_t>(y + RADIUS, x + RADIUS);
    Sorted5 v = {cv::v_load(pixel - 2), cv::v_load(pixel - 1), cv::v_load(pixel), cv::v_load(pixel + 1), cv::v_load(pixel + 2)};
    sortPairs<0, 1, 3, 4, 2, 4, 2, 3, 1, 4, 0, 3, 0, 2, 1, 3, 1, 2>(v);
    return v;
}

CV_ALWAYS_INLINE Sorted10 merge(const Sorted5& a, const Sorted5& b) {
    Sorted10 v = {a[0], a[1], a[2], a[3], a[4], b[0], b[1], b[2], b[3], b[4]};
    sortPairs<0, 5, 4, 9, 4, 5, 2, 7, 2, 4, 7, 5, 1, 6, 3, 8, 3, 6, 1, 2, 3, 4, 6, 7, 8, 5>(v);
    return {v[0], v[1], v[2], v[3], v[4], v[6], v[7], v[8], v[5], v[9]};
}

CV_ALWAYS_INLINE std::array<Vec, 6> middleSix(const Sorted10& a, const Sorted10& b) {
    std::array<Vec, 20> v = {a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7], a[8], a[9], b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7], b[8], b[9]};
    sortPairs<0, 10, 8, 18, 8, 10, 4, 14, 4, 8, 14, 10, 2, 12, 6, 16, 6, 12, 6, 8, 12, 14, 1, 11, 9, 19>(v);
    sortPairs<9, 11, 5, 15, 5, 9, 15, 11, 3, 13, 7, 17, 7, 13, 7, 9, 13, 15, 7, 8, 9, 12, 13, 14>(v);
    return {v[7], v[8], v[9], v[12], v[13], v[14]};
}

CV_ALWAYS_INLINE Vec sixthSmallest(const std::array<Vec, 6>& a, const Sorted5& b) {
    using cv::v_max;
    using cv::v_min;
    return v_max(v_max(v_max(a[0], v_min(a[1], b[4])), v_max(v_min(a[2], b[3]), v_min(a[3], b[2]))), v_max(v_min(a[4], b[1]), v_min(a[5], b[0])));
}

CV_ALWAYS_INLINE void store(cv::Mat& image, int y, int x, const Vec& v) {
    uint16_t* out = image.ptr<uint16_t>(y, x);
    if(x + LANES <= image.cols) {
        cv::v_store(out, v);
    } else {
        std::array<uint16_t, LANES> last;
        cv::v_store(last.data(), v);
        std::copy_n(last.data(), image.cols - x, out);
    }
}

struct WindowRows {
    Sorted5 twoAbove, current, below;
    Sorted10 upperPair;
};

}  // namespace median5

inline void median5x5(cv::Mat& image, cv::Mat& padded) {
    using namespace median5;
    cv::copyMakeBorder(image, padded, RADIUS, RADIUS + 1, RADIUS, RADIUS + LANES - 1, cv::BORDER_REPLICATE);  // Room for whole vectors and row pairs
    std::array<WindowRows, VECTORS_PER_STRIP> strip;
    for(int left = 0; left < image.cols; left += VECTORS_PER_STRIP * LANES) {
        const int vectors = std::min(VECTORS_PER_STRIP, (image.cols - left + LANES - 1) / LANES);
        for(int i = 0; i < vectors; ++i) {
            const int x = left + i * LANES;
            strip[i].twoAbove = sortNeighbours(padded, -2, x);
            strip[i].current = sortNeighbours(padded, 0, x);
            strip[i].below = sortNeighbours(padded, 1, x);
            strip[i].upperPair = merge(sortNeighbours(padded, -1, x), strip[i].current);
        }
        for(int y = 0; y < image.rows; y += 2) {
            for(int i = 0; i < vectors; ++i) {
                const int x = left + i * LANES;
                WindowRows& rows = strip[i];
                const Sorted5 twoBelow = sortNeighbours(padded, y + 2, x);
                const Sorted5 threeBelow = sortNeighbours(padded, y + 3, x);
                const Sorted10 lowerPair = merge(rows.below, twoBelow);
                const auto shared = middleSix(rows.upperPair, lowerPair);
                store(image, y, x, sixthSmallest(shared, rows.twoAbove));
                if(y + 1 < image.rows) store(image, y + 1, x, sixthSmallest(shared, threeBelow));
                rows.twoAbove = rows.current;
                rows.current = twoBelow;
                rows.below = threeBelow;
                rows.upperPair = lowerPair;
            }
        }
    }
}

}  // namespace detail
}  // namespace dai
