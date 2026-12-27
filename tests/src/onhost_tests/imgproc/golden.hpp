#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <string>
#include <vector>

#include "imgproc/ImageView.hpp"
#include "imgproc/Runtime.hpp"

#if defined(__x86_64__) && defined(__GLIBC__) && __GLIBC__ == 2 && __GLIBC_MINOR__ == 39
    #define GOLDEN_GLIBC_MATH
#endif

// Golden hashes in data/<module>.tsv are recorded from OpenCV 4.11.0 (x86-64 scalar) and checked at every CPU SIMD cap.
namespace golden {

using dai::imgproc::Elem;

struct Rng {
    std::uint64_t state;
    explicit Rng(std::uint64_t seed) : state(seed * 0x9E3779B97F4A7C15ull + 0x1234567ull) {}
    std::uint64_t next() {
        std::uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    int below(int n) {
        return static_cast<int>(next() % static_cast<std::uint64_t>(n));
    }
};

struct Plane {
    static constexpr std::size_t margin = 64;
    int width = 0, height = 0, channels = 1;
    Elem elem = Elem::U8;
    std::size_t stride = 0;
    std::vector<std::uint8_t> buf;

    Plane() = default;
    Plane(int w, int h, int ch, Elem e, int pad, std::uint64_t guardSeed) : width(w), height(h), channels(ch), elem(e), stride(rowBytes() + pad) {
        buf.resize(margin + stride * h + margin);
        Rng g(guardSeed);
        for(auto& b : buf) b = static_cast<std::uint8_t>(g.next());
    }
    std::size_t rowBytes() const {
        return static_cast<std::size_t>(width) * channels * dai::imgproc::elemSize(elem);
    }
    std::uint8_t* row(int y) {
        return buf.data() + margin + stride * y;
    }
    const std::uint8_t* row(int y) const {
        return buf.data() + margin + stride * y;
    }
    dai::imgproc::ConstImageView view() const {
        return dai::imgproc::ConstImageView::wrap(row(0), stride * height, width, height, static_cast<std::int64_t>(stride), elem, channels);
    }
    dai::imgproc::ImageView view() {
        return dai::imgproc::ImageView::wrap(row(0), stride * height, width, height, static_cast<std::int64_t>(stride), elem, channels);
    }
    std::vector<std::uint8_t> outside() const {
        std::vector<std::uint8_t> out(buf.begin(), buf.begin() + margin);
        for(int y = 0; y < height; ++y) out.insert(out.end(), row(y) + rowBytes(), row(y) + stride);
        out.insert(out.end(), buf.end() - margin, buf.end());
        return out;
    }
};

inline void fillNoise(Plane& p, std::uint64_t seed) {
    Rng g(seed);
    for(int y = 0; y < p.height; ++y)
        for(std::size_t x = 0; x < p.rowBytes(); ++x) p.row(y)[x] = static_cast<std::uint8_t>(g.next() >> 56);
}

inline void fillSmooth(Plane& p, std::uint64_t seed) {
    Rng g(seed);
    for(int y = 0; y < p.height; ++y)
        for(std::size_t x = 0; x < p.rowBytes(); ++x) {
            const int ramp = static_cast<int>((x * 255 / (p.rowBytes() + 1) + static_cast<std::size_t>(y) * 97 / p.height) & 255);
            p.row(y)[x] = static_cast<std::uint8_t>(std::clamp(ramp + g.below(9) - 4, 0, 255));
        }
}

template <typename Bits>
void unifyNans(std::uint8_t* bytes, std::size_t size, Bits infinity, Bits nan) {
    for(std::size_t i = 0; i + sizeof(Bits) <= size; i += sizeof(Bits)) {
        Bits v;
        std::memcpy(&v, bytes + i, sizeof v);
        if(static_cast<Bits>(v & (static_cast<Bits>(~Bits{0}) >> 1)) > infinity) std::memcpy(bytes + i, &nan, sizeof nan);
    }
}

struct Result {
    std::vector<std::uint8_t> bytes;
    bool outsideChanged = false;

    void add(const void* data, std::size_t size, Elem elem = Elem::U8) {
        const auto* p = static_cast<const std::uint8_t*>(data);
        bytes.insert(bytes.end(), p, p + size);
        auto* tail = bytes.data() + bytes.size() - size;
        if(elem == Elem::F16) unifyNans<std::uint16_t>(tail, size, 0x7c00, 0x7e00);
        if(elem == Elem::F32) unifyNans<std::uint32_t>(tail, size, 0x7f800000u, 0x7fc00000u);
        if(elem == Elem::F64) unifyNans<std::uint64_t>(tail, size, 0x7ff0000000000000ull, 0x7ff8000000000000ull);
    }
    void add(const Plane& out, const std::vector<std::uint8_t>& outsideBefore) {
        for(int y = 0; y < out.height; ++y) add(out.row(y), out.rowBytes(), out.elem);
        outsideChanged |= out.outside() != outsideBefore;
    }
    std::string hash() const {
        std::uint64_t h = 1469598103934665603ull;
        for(const auto b : bytes) h = (h ^ b) * 1099511628211ull;
        char text[17];
        std::snprintf(text, sizeof text, "%016llx", static_cast<unsigned long long>(h));
        return text;
    }
};

struct Case {
    std::string name;
    std::function<Result()> run;
};

inline std::vector<std::string> failures(const std::vector<Case>& cases, const std::string& listFile) {
    using dai::imgproc::SimdLevel;
    std::map<std::string, std::string> recorded;
    std::ifstream list(listFile);
    for(std::string name, hash; std::getline(list, name, '\t') && std::getline(list, hash);) recorded[name] = hash;

    std::vector<std::string> out;
    if(recorded.size() != cases.size())
        out.push_back(listFile + " has " + std::to_string(recorded.size()) + " cases, the test has " + std::to_string(cases.size()));
    for(int level = 0; level <= static_cast<int>(SimdLevel::Avx512); ++level) {
        if(static_cast<int>(dai::imgproc::setSimdCap(static_cast<SimdLevel>(level))) != level) break;
        for(const auto& c : cases) {
            const auto result = c.run();
            if(result.outsideChanged) out.push_back(c.name + " wrote outside the image, SIMD level " + std::to_string(level));
            if(result.hash() != recorded[c.name]) out.push_back(c.name + " has the hash " + result.hash() + ", SIMD level " + std::to_string(level));
        }
    }
    return out;
}

}  // namespace golden
