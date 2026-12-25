#pragma once
// Median of 16 bit pictures, 3x3 and 5x5, with a replicated border. The output bytes equal cv::medianBlur. The 5x5 method (sorted columns that
// two output rows share) comes from the branch opencv_rewrite

#include <algorithm>
#include <cstdint>
#include <cstring>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif

namespace dai {
namespace gate {
namespace median16 {

constexpr int LANES = 8;  // pixels in one vector

#ifdef __aarch64__
using Vec = uint16x8_t;
inline Vec load(const uint16_t* p) {
    return vld1q_u16(p);
}
inline void store(uint16_t* p, Vec v) {
    vst1q_u16(p, v);
}
inline Vec vmin(Vec a, Vec b) {
    return vminq_u16(a, b);
}
inline Vec vmax(Vec a, Vec b) {
    return vmaxq_u16(a, b);
}
template <int K>
Vec shift(Vec a, Vec b) {  // lanes K .. K + 7 of a followed by b
    return vextq_u16(a, b, K);
}
#else
struct Vec {
    uint16_t v[LANES];
};
inline Vec load(const uint16_t* p) {
    Vec r;
    std::memcpy(r.v, p, sizeof(r.v));
    return r;
}
inline void store(uint16_t* p, Vec a) {
    std::memcpy(p, a.v, sizeof(a.v));
}
inline Vec vmin(Vec a, Vec b) {
    for(int i = 0; i < LANES; ++i) a.v[i] = std::min(a.v[i], b.v[i]);
    return a;
}
inline Vec vmax(Vec a, Vec b) {
    for(int i = 0; i < LANES; ++i) a.v[i] = std::max(a.v[i], b.v[i]);
    return a;
}
template <int K>
Vec shift(Vec a, Vec b) {  // lanes K .. K + 7 of a followed by b
    Vec r;
    for(int i = 0; i < LANES; ++i) r.v[i] = i + K < LANES ? a.v[i + K] : b.v[i + K - LANES];
    return r;
}
#endif

inline void sortPair(Vec& a, Vec& b) {
    const Vec low = vmin(a, b);
    b = vmax(a, b);
    a = low;
}
inline Vec median3(Vec a, Vec b, Vec c) {
    return vmax(vmin(a, b), vmin(vmax(a, b), c));
}

struct Img16 {
    const uint16_t* data;
    int64_t step;  // bytes
    int width, height;
    const uint16_t* row(int y) const {  // rows outside of the picture repeat the first or last row
        return reinterpret_cast<const uint16_t*>(reinterpret_cast<const uint8_t*>(data) + step * std::clamp(y, 0, height - 1));
    }
};
inline uint16_t* outputRow(uint16_t* dst, int64_t dstStep, int y) {
    return reinterpret_cast<uint16_t*>(reinterpret_cast<uint8_t*>(dst) + dstStep * y);
}

// Copies the columns x0 - radius .. x0 + count + radius of one row and repeats the border pixels
inline void copyPadded(const Img16& src, int y, int x0, int count, int radius, uint16_t* out) {
    const uint16_t* row = src.row(y);
    const int first = std::min(std::max(x0 - radius, 0), src.width), last = std::min(x0 + count + radius, src.width);
    int i = 0;
    for(; x0 - radius + i < 0; ++i) out[i] = row[0];
    std::memcpy(out + i, row + first, sizeof(uint16_t) * (last - first));
    for(i += last - first; i < count + 2 * radius; ++i) out[i] = row[src.width - 1];
}

// The columns of the windows of two output rows, each sorted. Both windows contain the two middle input rows
struct SortedColumns3 {
    Vec low0, mid0, high0, low1, mid1, high1;
};
inline SortedColumns3 sortColumns3(const uint16_t* const* rows, int x) {
    Vec a = load(rows[1] + x), b = load(rows[2] + x);
    sortPair(a, b);
    const Vec above = load(rows[0] + x), below = load(rows[3] + x), restAbove = vmax(a, above), restBelow = vmax(a, below);
    return {vmin(a, above), vmin(restAbove, b), vmax(restAbove, b), vmin(a, below), vmin(restBelow, b), vmax(restBelow, b)};
}
// Median of three sorted columns: the median of the largest low, the median mid and the smallest high value. a and b are neighbouring vectors
inline Vec medianOfColumns3(Vec lowA, Vec lowB, Vec midA, Vec midB, Vec highA, Vec highB) {
    return median3(vmax(vmax(lowA, shift<1>(lowA, lowB)), shift<2>(lowA, lowB)),
                   median3(midA, shift<1>(midA, midB), shift<2>(midA, midB)),
                   vmin(vmin(highA, shift<1>(highA, highB)), shift<2>(highA, highB)));
}
// `count` columns of two output rows from four input rows, which start one column further left. out1 is nullptr after the last row
inline void medianRows3(const uint16_t* const* rows, uint16_t* out0, uint16_t* out1, int count) {
    SortedColumns3 a = sortColumns3(rows, 0);
    for(int x = 0; x < count; x += LANES) {
        const SortedColumns3 b = sortColumns3(rows, x + LANES);
        store(out0 + x, medianOfColumns3(a.low0, b.low0, a.mid0, b.mid0, a.high0, b.high0));
        if(out1) store(out1 + x, medianOfColumns3(a.low1, b.low1, a.mid1, b.mid1, a.high1, b.high1));
        a = b;
    }
}

// Filters the output rows y0 .. y1 - 1. src and dst must be different buffers
inline void median3x3(const Img16& src, uint16_t* dst, int64_t dstStep, int y0, int y1) {
    const int inner = src.width > 3 * LANES ? (src.width - 1 - 2 * LANES) / LANES * LANES : 0;  // columns after the first vector that need no border
    for(int y = y0; y < y1; y += 2) {
        uint16_t *out0 = outputRow(dst, dstStep, y), *out1 = y + 1 < y1 ? outputRow(dst, dstStep, y + 1) : nullptr;
        const uint16_t* rows[4];
        const auto edge = [&](int x0) {  // one vector that touches the left or right border
            alignas(32) uint16_t padded[4][4 * LANES], result[2][LANES];
            const int count = std::min(LANES, src.width - x0);
            for(int k = 0; k < 4; ++k) {
                copyPadded(src, y - 1 + k, x0, 2 * LANES, 1, padded[k]);
                rows[k] = padded[k];
            }
            medianRows3(rows, result[0], result[1], LANES);
            std::memcpy(out0 + x0, result[0], sizeof(uint16_t) * count);
            if(out1) std::memcpy(out1 + x0, result[1], sizeof(uint16_t) * count);
        };
        edge(0);
        if(inner > 0) {
            for(int k = 0; k < 4; ++k) rows[k] = src.row(y - 1 + k) + LANES - 1;
            medianRows3(rows, out0 + LANES, out1 ? out1 + LANES : nullptr, inner);
        }
        for(int x = LANES + inner; x < src.width; x += LANES) edge(x);
    }
}

constexpr int TILE = 256;  // columns that the 5x5 filter handles together, so that its intermediate rows stay in the first level cache
using Sorted5 = uint16_t[5][TILE + LANES];
using Sorted10 = uint16_t[10][TILE + LANES];
// The short loops over k are unrolled: otherwise GCC keeps the vectors in memory at -O2 and the filter takes 1.7 times as long

// Sorts the five horizontal neighbours of each pixel of one input row
inline void sortRow5(const Img16& src, int y, int x0, int count, Sorted5& out) {
    alignas(32) uint16_t padded[TILE + 4 + LANES];
    copyPadded(src, y, x0, count, 2, padded);
    for(int x = 0; x < count; x += LANES) {
        Vec v[5];
#pragma GCC unroll 10
        for(int k = 0; k < 5; ++k) v[k] = load(padded + x + k);
        // Sorting network for five values
        sortPair(v[0], v[1]);
        sortPair(v[3], v[4]);
        sortPair(v[2], v[4]);
        sortPair(v[2], v[3]);
        sortPair(v[1], v[4]);
        sortPair(v[0], v[3]);
        sortPair(v[0], v[2]);
        sortPair(v[1], v[3]);
        sortPair(v[1], v[2]);
#pragma GCC unroll 10
        for(int k = 0; k < 5; ++k) store(out[k] + x, v[k]);
    }
}
inline void mergeRows5(const Sorted5& a, const Sorted5& b, int count, Sorted10& out) {
    for(int x = 0; x < count; x += LANES) {
        Vec v[10];
#pragma GCC unroll 10
        for(int k = 0; k < 5; ++k) {
            v[k] = load(a[k] + x);
            v[k + 5] = load(b[k] + x);
        }
        // Merges two sorted fives into one sorted ten; the value of rank k ends in v[order[k]]
        sortPair(v[0], v[5]);
        sortPair(v[4], v[9]);
        sortPair(v[4], v[5]);
        sortPair(v[2], v[7]);
        sortPair(v[2], v[4]);
        sortPair(v[7], v[5]);
        sortPair(v[1], v[6]);
        sortPair(v[3], v[8]);
        sortPair(v[3], v[6]);
        sortPair(v[1], v[2]);
        sortPair(v[3], v[4]);
        sortPair(v[6], v[7]);
        sortPair(v[8], v[5]);
        constexpr int order[10] = {0, 1, 2, 3, 4, 6, 7, 8, 5, 9};
#pragma GCC unroll 10
        for(int k = 0; k < 10; ++k) store(out[k] + x, v[order[k]]);
    }
}
// Two output rows from the four input rows that both windows contain (upper and lower pair) and the row that only one of them contains
inline void medianRows5(
    const Sorted10& upper, const Sorted10& lower, const Sorted5& above, const Sorted5& below, uint16_t* out0, uint16_t* out1, int width, int count) {
    const auto put = [width](uint16_t* out, int x, Vec v) {
        if(x + LANES <= width) {
            store(out + x, v);
        } else {
            uint16_t last[LANES];
            store(last, v);
            std::memcpy(out + x, last, sizeof(uint16_t) * (width - x));
        }
    };
    for(int x = 0; x < count; x += LANES) {
        Vec p[10], q[10];
#pragma GCC unroll 10
        for(int k = 0; k < 10; ++k) {
            p[k] = load(upper[k] + x);
            q[k] = load(lower[k] + x);
        }
        // Selection network: the ranks 7 to 12 of the twenty shared values end in p[7], p[8], p[9], q[2], q[3], q[4]. No other can be the median of 25
        q[0] = vmax(p[0], q[0]);
        p[8] = vmin(p[8], q[8]);
        sortPair(p[8], q[0]);
        sortPair(p[4], q[4]);
        p[8] = vmax(p[4], p[8]);
        q[4] = vmin(q[4], q[0]);
        q[2] = vmax(p[2], q[2]);
        p[6] = vmin(p[6], q[6]);
        sortPair(p[6], q[2]);
        p[8] = vmax(p[6], p[8]);
        sortPair(q[2], q[4]);
        q[1] = vmax(p[1], q[1]);
        p[9] = vmin(p[9], q[9]);
        sortPair(p[9], q[1]);
        sortPair(p[5], q[5]);
        p[9] = vmax(p[5], p[9]);
        q[5] = vmin(q[5], q[1]);
        q[3] = vmax(p[3], q[3]);
        p[7] = vmin(p[7], q[7]);
        sortPair(p[7], q[3]);
        sortPair(p[7], p[9]);
        q[3] = vmin(q[3], q[5]);
        sortPair(p[7], p[8]);
        sortPair(p[9], q[2]);
        sortPair(q[3], q[4]);
        // The sixth smallest of these six and the five values of the remaining row, both sorted
        const auto medianWith = [&](const Sorted5& row) {
            return vmax(vmax(vmax(p[7], vmin(p[8], load(row[4] + x))), vmax(vmin(p[9], load(row[3] + x)), vmin(q[2], load(row[2] + x)))),
                        vmax(vmin(q[3], load(row[1] + x)), vmin(q[4], load(row[0] + x))));
        };
        put(out0, x, medianWith(above));
        if(out1) put(out1, x, medianWith(below));
    }
}

// Filters the output rows y0 .. y1 - 1. src and dst must be different buffers
inline void median5x5(const Img16& src, uint16_t* dst, int64_t dstStep, int y0, int y1) {
    alignas(32) static thread_local Sorted5 sorted[6];  // ring of the input rows y - 2 .. y + 3
    alignas(32) static thread_local Sorted10 pairs[2];
    const auto ring = [](int y) -> Sorted5& { return sorted[(y + 6) % 6]; };
    for(int x0 = 0; x0 < src.width; x0 += TILE) {
        const int width = std::min(TILE, src.width - x0), count = (width + LANES - 1) / LANES * LANES;
        for(int y = y0 - 2; y <= y0 + 1; ++y) sortRow5(src, y, x0, count, ring(y));
        mergeRows5(ring(y0 - 1), ring(y0), count, pairs[0]);
        int lower = 1;
        for(int y = y0; y < y1; y += 2, lower ^= 1) {
            sortRow5(src, y + 2, x0, count, ring(y + 2));
            sortRow5(src, y + 3, x0, count, ring(y + 3));
            mergeRows5(ring(y + 1), ring(y + 2), count, pairs[lower]);
            uint16_t *out0 = outputRow(dst, dstStep, y) + x0, *out1 = y + 1 < y1 ? outputRow(dst, dstStep, y + 1) + x0 : nullptr;
            medianRows5(pairs[lower ^ 1], pairs[lower], ring(y - 2), ring(y + 3), out0, out1, width, count);
        }
    }
}

}  // namespace median16
}  // namespace gate
}  // namespace dai
