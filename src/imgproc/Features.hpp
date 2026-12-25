#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "imgproc/Geometry.hpp"
#include "imgproc/ImageView.hpp"

namespace dai {
namespace imgproc {
struct KeyPoint {
    float x = 0.0f;
    float y = 0.0f;
    float angle = -1.0f;
    float response = 0.0f;
    int octave = 0;
};

struct Match {
    int query = -1;
    int train = -1;
};

struct ImageFeatures {
    static constexpr int descriptorBytes = 32;

    Size imageSize;
    std::vector<KeyPoint> keypoints;
    std::vector<std::uint8_t> descriptors;
};

struct DotMatches {
    std::vector<std::uint32_t> bestTarget;
    std::vector<double> bestValue;
    std::vector<std::uint32_t> bestReference;
};

ImageFeatures orbFeatures(const ConstImageView& image, int maxFeatures);

std::vector<Match> matchFeatures(const ImageFeatures& features1, const ImageFeatures& features2, float matchConf, std::uint64_t& rngState);

DotMatches matchByDotProduct(const double* reference, std::size_t referenceCount, const double* target, std::size_t targetCount, std::size_t size);
}  // namespace imgproc
}  // namespace dai
