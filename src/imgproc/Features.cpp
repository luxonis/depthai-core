// Ported from OpenCV 4.11.0 modules/features2d/src/orb.cpp, modules/features2d/src/keypoint.cpp, license: notices/opencv-derived-LICENSE

#include "imgproc/Features.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "imgproc/Color.hpp"
#include "imgproc/Filter.hpp"
#include "imgproc/Image.hpp"
#include "imgproc/Resize.hpp"
#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {
namespace {
constexpr int kLevels = 8;
constexpr double kScaleFactor = 1.2F;
constexpr int kFastThreshold = 20;
constexpr int kEdgeThreshold = 31;

struct Points {
    std::vector<float> xs, ys, values;

    Points(const std::vector<KeyPoint>& kps, float scale) : values(kps.size()) {
        for(const auto& k : kps) {
            xs.push_back(k.x * scale);
            ys.push_back(k.y * scale);
        }
    }
    std::uint32_t size() const {
        return static_cast<std::uint32_t>(xs.size());
    }
};

int cvRoundFloat(float v) {
    return static_cast<int>(std::nearbyint(v));
}

void retainBest(std::vector<KeyPoint>& keypoints, int nPoints) {
    if(nPoints < 0 || keypoints.size() <= static_cast<std::size_t>(nPoints)) return;
    if(nPoints == 0) {
        keypoints.clear();
        return;
    }
    std::nth_element(
        keypoints.begin(), keypoints.begin() + nPoints - 1, keypoints.end(), [](const KeyPoint& a, const KeyPoint& b) { return a.response > b.response; });
    const float ambiguous = keypoints[nPoints - 1].response;
    const auto newEnd = std::partition(keypoints.begin() + nPoints, keypoints.end(), [ambiguous](const KeyPoint& k) { return k.response >= ambiguous; });
    keypoints.resize(static_cast<std::size_t>(newEnd - keypoints.begin()));
}

void runByImageBorder(std::vector<KeyPoint>& keypoints, Size size, int border) {
    if(size.height <= 2 * border || size.width <= 2 * border) {
        keypoints.clear();
        return;
    }
    keypoints.erase(std::remove_if(keypoints.begin(),
                                   keypoints.end(),
                                   [&](const KeyPoint& k) {
                                       const int x = cvRoundFloat(k.x), y = cvRoundFloat(k.y);
                                       return !(x >= border && x < size.width - border && y >= border && y < size.height - border);
                                   }),
                    keypoints.end());
}

std::vector<KeyPoint> fastLayer(const ConstImageView& layer) {
    const auto capacity = static_cast<std::uint32_t>((layer.width() + 1) / 2 * ((layer.height() + 1) / 2));
    std::vector<std::int32_t> xs(capacity), ys(capacity), scores(capacity);
    std::uint32_t count = 0;
    check(dai_features_fast(layer.abi(), kFastThreshold, kEdgeThreshold, xs.data(), ys.data(), scores.data(), capacity, &count), "orbFeatures");
    std::vector<KeyPoint> out(count);
    for(std::uint32_t i = 0; i < count; ++i) {
        out[i].x = static_cast<float>(xs[i]);
        out[i].y = static_cast<float>(ys[i]);
        out[i].response = static_cast<float>(scores[i]);
    }
    return out;
}

ConstImageView descriptorView(const ImageFeatures& f) {
    const auto rows = static_cast<int>(f.descriptors.size() / ImageFeatures::descriptorBytes);
    return ConstImageView::wrap(f.descriptors.data(), f.descriptors.size(), ImageFeatures::descriptorBytes, rows, ImageFeatures::descriptorBytes, Elem::U8, 1);
}

void addLevel(ImageFeatures& f, const ConstImageView& layer, int level, float scale, int wanted) {
    auto kps = fastLayer(layer);
    retainBest(kps, 2 * wanted);
    Points corners(kps, 1.0F);
    check(dai_features_orb_harris(layer.abi(), corners.xs.data(), corners.ys.data(), corners.size(), corners.values.data()), "orbFeatures");
    for(std::size_t i = 0; i < kps.size(); ++i) kps[i].response = corners.values[i];

    retainBest(kps, wanted);
    Points best(kps, 1.0F);
    check(dai_features_orb_angles(layer.abi(), best.xs.data(), best.ys.data(), best.size(), best.values.data()), "orbFeatures");
    for(std::size_t i = 0; i < kps.size(); ++i) {
        kps[i].octave = level;
        kps[i].angle = best.values[i];
        kps[i].x *= scale;
        kps[i].y *= scale;
    }

    runByImageBorder(kps, f.imageSize, kEdgeThreshold);
    if(kps.empty()) return;
    Image blurred(layer.width(), layer.height(), Elem::U8, 1);
    gaussianBlur(layer, blurred.view());
    Points centers(kps, 1.0F / scale);
    for(std::size_t i = 0; i < kps.size(); ++i) centers.values[i] = kps[i].angle;
    const auto offset = f.descriptors.size();
    f.descriptors.resize(offset + kps.size() * ImageFeatures::descriptorBytes);
    check(dai_features_orb_descriptors(
              blurred.view().abi(), centers.xs.data(), centers.ys.data(), centers.values.data(), centers.size(), f.descriptors.data() + offset),
          "orbFeatures");
    f.keypoints.insert(f.keypoints.end(), kps.begin(), kps.end());
}
}  // namespace

ImageFeatures orbFeatures(const ConstImageView& image, int maxFeatures) {
    ImageFeatures f;
    f.imageSize = image.size();
    if(image.empty()) return f;
    if(image.elem() != Elem::U8 || (image.channels() != 1 && image.channels() != 3 && image.channels() != 4))
        throw std::runtime_error("dai::imgproc::orbFeatures: the image must be U8 with 1, 3 or 4 channels");
    std::array<std::int32_t, kLevels> perLevel{};
    check(dai_features_orb_level_features(maxFeatures, perLevel.data()), "orbFeatures");
    Image owned;
    ConstImageView layer = image;
    if(image.channels() != 1) {
        owned = Image(image.width(), image.height(), Elem::U8, 1);
        bgrToGray(image, owned.view());
        layer = owned.view();
    }
    for(int level = 0; level < kLevels; ++level) {
        const auto scale = static_cast<float>(std::pow(kScaleFactor, level));
        if(level > 0) {
            Image next(cvRoundFloat(image.width() * (1.0F / scale)), cvRoundFloat(image.height() * (1.0F / scale)), Elem::U8, 1);
            resize(layer, next.view(), Interp::LinearExact);
            owned = std::move(next);
            layer = owned.view();
        }
        addLevel(f, layer, level, scale, perLevel[level]);
    }
    return f;
}

std::vector<Match> matchFeatures(const ImageFeatures& features1, const ImageFeatures& features2, float matchConf, std::uint64_t& rngState) {
    const std::size_t n1 = features1.keypoints.size(), n2 = features2.keypoints.size();
    if(n1 == 0 && n2 == 0) return {};
    const auto capacity = static_cast<std::uint32_t>(n1 + n2);
    std::vector<std::int32_t> queries(capacity), trains(capacity);
    std::uint32_t count = 0;
    const auto d1 = descriptorView(features1), d2 = descriptorView(features2);
    check(dai_features_match(d1.abi(), d2.abi(), matchConf, &rngState, queries.data(), trains.data(), capacity, &count), "matchFeatures");
    std::vector<Match> out(count);
    for(std::uint32_t i = 0; i < count; ++i) out[i] = {queries[i], trains[i]};
    return out;
}

DotMatches matchByDotProduct(const double* reference, std::size_t referenceCount, const double* target, std::size_t targetCount, std::size_t size) {
    DotMatches out{std::vector<std::uint32_t>(referenceCount), std::vector<double>(referenceCount), std::vector<std::uint32_t>(targetCount)};
    check(dai_features_dot_match(reference,
                                 static_cast<std::uint32_t>(referenceCount),
                                 target,
                                 static_cast<std::uint32_t>(targetCount),
                                 static_cast<std::uint32_t>(size),
                                 out.bestTarget.data(),
                                 out.bestValue.data(),
                                 out.bestReference.data()),
          "matchByDotProduct");
    return out;
}
}  // namespace imgproc
}  // namespace dai
