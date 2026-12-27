#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <utility>
#include <vector>

#ifdef __aarch64__
    #include <arm_neon.h>
#endif
#ifdef _MSC_VER
    #include <intrin.h>
#endif

namespace dai {

class SpeckleRuns {
   public:
    template <typename T>
    void run(T* image, size_t stride, int width, int height, int maxSize, int maxDiff) {
        const auto row = [&](int y) { return reinterpret_cast<T*>(reinterpret_cast<uint8_t*>(image) + stride * y); };
        reserve(width, height);
        compareRow<T>(row(0), nullptr, width, maxDiff, nullptr, current);
        int runCount = 0;
        for(int y = 0; y < height; ++y) {
            if(y + 1 < height) {
                compareRow(row(y + 1), row(y), width, maxDiff, current.valid.data(), next);
            } else {
                std::fill(next.above.begin(), next.above.end(), 0);
            }
            if(maxSize > 0) clearSinglePixels(row(y));
            firstRun[y] = runCount;
            runCount = markRuns(runCount);
            if(y > 0) linkRuns(firstRun[y - 1], firstRun[y]);
            std::swap(previous, current);
            std::swap(current, next);
        }
        firstRun[height] = runCount;
        for(int y = 0; y < height; ++y) clearSmallAreas(row(y), firstRun[y], firstRun[y + 1], maxSize);
    }

   private:
    static constexpr int WORD = 64;

    struct Run {
        uint16_t begin, end;
    };

    struct WordBits {
        uint64_t valid = 0, left = 0, above = 0;
    };

    struct RowBits {
        std::vector<uint64_t> valid;  // pixel is not 0
        std::vector<uint64_t> left;   // pixel connects to its left neighbour
        std::vector<uint64_t> above;  // pixel connects to the row above
    };

    static int firstBit(uint64_t bits, int word) {
#ifdef _MSC_VER
        unsigned long bit = 0;
        _BitScanForward64(&bit, bits);
        return word * WORD + static_cast<int>(bit);
#else
        return word * WORD + __builtin_ctzll(bits);
#endif
    }

    static uint64_t connectsToRight(const RowBits& row, int word) {
        return row.left[word] >> 1 | row.left[word + 1] << 63;
    }

    template <typename T>
    static WordBits compareWord(const T* pixels, const T* up, int begin, int end, int maxDiff) {
        WordBits bits;
        for(int x = begin; x < end; ++x) {
            const int bit = x - begin;
            bits.valid |= uint64_t(pixels[x] != 0) << bit;
            bits.left |= uint64_t(x > 0 && std::abs(pixels[x] - pixels[x - 1]) <= maxDiff) << bit;
            bits.above |= uint64_t(up && std::abs(pixels[x] - up[x]) <= maxDiff) << bit;
        }
        return bits;
    }

#ifdef __aarch64__
    __attribute__((always_inline)) static inline int16x8_t load(const int16_t* pixels) {
        return vld1q_s16(pixels);
    }

    __attribute__((always_inline)) static inline int16x8_t load(const uint8_t* pixels) {
        return vreinterpretq_s16_u16(vmovl_u8(vld1_u8(pixels)));
    }

    template <typename T>
    __attribute__((always_inline)) static inline WordBits compareWordNeon(const T* pixels, const T* up, int maxDiff) {
        const uint16x8_t limit = vdupq_n_u16(uint16_t(std::min(maxDiff, 65535)));
        const uint8x16_t bitOfLane = vreinterpretq_u8_u64(vdupq_n_u64(0x8040201008040201ull));
        const auto pack = [&](uint16x8_t low, uint16x8_t high) {
            return vandq_u8(vuzp1q_u8(vreinterpretq_u8_u16(low), vreinterpretq_u8_u16(high)), bitOfLane);
        };
        const auto near = [&](int16x8_t a, int16x8_t b) { return vcleq_u16(vreinterpretq_u16_s16(vabdq_s16(a, b)), limit); };
        const auto join = [](const uint8x16_t* parts) { return vpaddq_u8(vpaddq_u8(parts[0], parts[1]), vpaddq_u8(parts[2], parts[3])); };
        uint8x16_t valid[4], left[4], above[4];
        for(int i = 0; i < 4; ++i) {
            const T* p = pixels + 16 * i;
            const T* u = up + 16 * i;
            const int16x8_t low = load(p), high = load(p + 8);
            valid[i] = pack(vtstq_s16(low, low), vtstq_s16(high, high));
            left[i] = pack(near(low, load(p - 1)), near(high, load(p + 7)));
            above[i] = pack(near(low, load(u)), near(high, load(u + 8)));
        }
        const uint64x2_t validLeft = vreinterpretq_u64_u8(vpaddq_u8(join(valid), join(left)));
        const uint8x16_t aboveBytes = join(above);
        WordBits bits;
        bits.valid = vgetq_lane_u64(validLeft, 0);
        bits.left = vgetq_lane_u64(validLeft, 1);
        bits.above = vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(aboveBytes, aboveBytes)), 0);
        return bits;
    }
#endif

    template <typename T>
    static void compareRow(const T* pixels, const T* up, int width, int maxDiff, const uint64_t* validUp, RowBits& out) {
        uint64_t lastValid = 0;
        for(int word = 0; word * WORD < width; ++word) {
            const int begin = word * WORD, end = std::min(begin + WORD, width);
            WordBits bits;
#ifdef __aarch64__
            if(begin > 0 && up && end - begin == WORD && maxDiff >= 0) {
                bits = compareWordNeon(pixels + begin, up + begin, maxDiff);
            } else
#endif
            {
                bits = compareWord(pixels, up, begin, end, maxDiff);
            }
            out.valid[word] = bits.valid;
            out.left[word] = bits.left & bits.valid & (bits.valid << 1 | lastValid);
            out.above[word] = up ? bits.above & bits.valid & validUp[word] : 0;
            lastValid = bits.valid >> 63;
        }
    }

    void reserve(int width, int height) {
        const size_t pixels = size_t(width) * height;
        if(capacity < pixels) {
            parentOrSize.reset(new int32_t[pixels]);
            runs.reset(new Run[pixels]);
            capacity = pixels;
        }
        firstRun.resize(height + 1);
        words = (width + WORD - 1) / WORD;
        for(RowBits* row : {&previous, &current, &next}) {
            for(auto* bits : {&row->valid, &row->left, &row->above}) bits->assign(words + 1, 0);
        }
    }

    template <typename T>
    void clearSinglePixels(T* pixels) {
        for(int word = 0; word < words; ++word) {
            const uint64_t connected = current.left[word] | connectsToRight(current, word) | current.above[word] | next.above[word];
            const uint64_t single = current.valid[word] & ~connected;
            current.valid[word] ^= single;
            for(uint64_t bits = single; bits; bits &= bits - 1) pixels[firstBit(bits, word)] = 0;
        }
    }

    int markRuns(int run) {
        int opened = run, closed = run;
        for(int word = 0; word < words; ++word) {
            const uint64_t begins = current.valid[word] & ~current.left[word];
            for(uint64_t bits = begins; bits; bits &= bits - 1) runs[opened++].begin = uint16_t(firstBit(bits, word));
        }
        for(int word = 0; word < words; ++word) {
            const uint64_t ends = current.valid[word] & ~connectsToRight(current, word);
            for(uint64_t bits = ends; bits; bits &= bits - 1, ++closed) {
                const int end = firstBit(bits, word) + 1;
                runs[closed].end = uint16_t(end);
                parentOrSize[closed] = runs[closed].begin - end;
            }
        }
        return closed;
    }

    int findRoot(int run) {
        int32_t* parent = parentOrSize.get();
        while(parent[run] >= 0) {
            if(parent[parent[run]] >= 0) parent[run] = parent[parent[run]];
            run = parent[run];
        }
        return run;
    }

    void linkRuns(int runAbove, int run) {
        uint64_t lastLink = 0;
        for(int word = 0; word < words; ++word) {
            const uint64_t links = current.above[word];
            const uint64_t repeated = (links << 1 | lastLink) & current.left[word] & previous.left[word];
            lastLink = links >> 63;
            for(uint64_t bits = links & ~repeated; bits; bits &= bits - 1) {
                const int x = firstBit(bits, word);
                while(runs[runAbove].end <= x) ++runAbove;
                while(runs[run].end <= x) ++run;
                int root = findRoot(runAbove), other = findRoot(run);
                if(root == other) continue;
                if(root > other) std::swap(root, other);
                parentOrSize[root] += parentOrSize[other];
                parentOrSize[other] = root;
            }
        }
    }

    template <typename T>
    void clearSmallAreas(T* pixels, int begin, int end, int maxSize) {
        for(int run = begin; run < end; ++run) {
            if(-parentOrSize[findRoot(run)] <= maxSize) std::fill(pixels + runs[run].begin, pixels + runs[run].end, 0);
        }
    }

    std::unique_ptr<int32_t[]> parentOrSize;  // of each run: parent index, or minus the size of the area
    std::unique_ptr<Run[]> runs;
    size_t capacity = 0;
    int words = 0;
    std::vector<int> firstRun;  // of each row
    RowBits previous, current, next;
};

}  // namespace dai
