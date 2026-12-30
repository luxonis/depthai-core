// Ported from OpenCV 4.11.0 modules/stitching/src/motion_estimators.cpp, license: notices/opencv-derived-LICENSE

#include "imgproc/Estimate.hpp"

#include <dai_imgproc.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>

#include "imgproc/Runtime.hpp"

namespace dai {
namespace imgproc {
namespace {
struct ImageMatches {
    std::vector<Match> matches;
    std::vector<std::uint8_t> inliers;
    int numInliers = 0;
    bool hasH = false;
    Mat3 H;
    double confidence = 0.0;
};

struct GraphEdge {
    int from;
    int to;
    float weight;
};

const KeyPoint& keypointAt(const ImageFeatures& features, int index) {
    if(index < 0 || static_cast<std::size_t>(index) >= features.keypoints.size())
        throw std::runtime_error("dai::imgproc::estimateTransform: a match refers to a keypoint that does not exist");
    return features.keypoints[static_cast<std::size_t>(index)];
}

ImageMatches dual(const ImageMatches& m) {
    ImageMatches d = m;
    if(d.hasH) m.H.invert(d.H);
    for(auto& match : d.matches) std::swap(match.query, match.train);
    return d;
}

std::vector<ImageMatches> matchAll(const std::vector<const ImageFeatures*>& features,
                                   const std::vector<std::pair<int, int>>& pairs,
                                   const std::vector<std::vector<Match>>& rawMatches) {
    const std::size_t numPairs = pairs.size();
    std::vector<std::int32_t> offsets{0}, sizes;
    std::vector<float> pts1, pts2;
    for(std::size_t k = 0; k < numPairs; ++k) {
        const auto& f1 = *features[static_cast<std::size_t>(pairs[k].first)];
        const auto& f2 = *features[static_cast<std::size_t>(pairs[k].second)];
        for(const auto& m : rawMatches[k]) {
            const auto& p1 = keypointAt(f1, m.query);
            const auto& p2 = keypointAt(f2, m.train);
            pts1.insert(pts1.end(), {p1.x, p1.y});
            pts2.insert(pts2.end(), {p2.x, p2.y});
        }
        offsets.push_back(offsets.back() + static_cast<std::int32_t>(rawMatches[k].size()));
        sizes.insert(sizes.end(), {f1.imageSize.width, f1.imageSize.height, f2.imageSize.width, f2.imageSize.height});
    }
    const auto total = static_cast<std::size_t>(offsets.back());
    std::vector<std::uint8_t> mask(total, 0), hasH(numPairs, 0);
    std::vector<double> h(numPairs * 9, 0.0), confidence(numPairs, 0.0);
    std::vector<std::int32_t> inliers(numPairs, 0);
    check(dai_estimate_match_pairs(static_cast<std::int32_t>(numPairs),
                                   offsets.data(),
                                   pts1.data(),
                                   pts2.data(),
                                   sizes.data(),
                                   mask.data(),
                                   h.data(),
                                   hasH.data(),
                                   inliers.data(),
                                   confidence.data()),
          "pairwiseMatches");
    std::vector<ImageMatches> out(numPairs);
    for(std::size_t k = 0; k < numPairs; ++k) {
        auto& m = out[k];
        m.matches = rawMatches[k];
        if(m.matches.size() >= 6) m.inliers.assign(mask.begin() + offsets[k], mask.begin() + offsets[k + 1]);
        m.numInliers = inliers[k];
        m.hasH = hasH[k] != 0;
        if(m.hasH) {
            std::array<double, 9> values{};
            std::copy(h.begin() + static_cast<std::ptrdiff_t>(k * 9), h.begin() + static_cast<std::ptrdiff_t>(k * 9 + 9), values.begin());
            m.H = Mat3(values);
        }
        m.confidence = confidence[k];
    }
    return out;
}

double pairScore(const ImageMatches& m) {
    return std::max(0.0, m.confidence) * static_cast<double>(std::max(0, m.numInliers));
}

void estimateCameras(const std::vector<const ImageFeatures*>& features,
                     const std::vector<ImageMatches>& pairwise,
                     const EstimateConfig& config,
                     EstimateResult& result) {
    const auto n = features.size();
    std::vector<std::int32_t> sizes, kpOffsets{0}, mOffsets{0}, matches, inliers(n * n), edgeIndices;
    std::vector<float> kp;
    std::vector<double> h(n * n * 9, 0.0), confidence(n * n);
    std::vector<std::uint8_t> hasH(n * n), mask;
    for(const auto* f : features) {
        sizes.insert(sizes.end(), {f->imageSize.width, f->imageSize.height});
        for(const auto& p : f->keypoints) kp.insert(kp.end(), {p.x, p.y});
        kpOffsets.push_back(static_cast<std::int32_t>(kp.size() / 2));
    }
    std::vector<GraphEdge> edges;
    for(std::size_t k = 0; k < n * n; ++k) {
        const auto& m = pairwise[k];
        const std::size_t i = k / n, j = k % n;
        hasH[k] = m.hasH ? 1 : 0;
        if(m.hasH) {
            std::copy(m.H.values().begin(), m.H.values().end(), h.begin() + static_cast<std::ptrdiff_t>(k * 9));
            edges.push_back({static_cast<int>(i), static_cast<int>(j), static_cast<float>(m.numInliers)});
        }
        inliers[k] = m.numInliers;
        confidence[k] = m.confidence;
        if(i < j && m.inliers.size() == m.matches.size()) {
            for(const auto& match : m.matches) matches.insert(matches.end(), {match.query, match.train});
            mask.insert(mask.end(), m.inliers.begin(), m.inliers.end());
        }
        mOffsets.push_back(static_cast<std::int32_t>(mask.size()));
    }
    std::sort(edges.begin(), edges.end(), [](const GraphEdge& a, const GraphEdge& b) { return a.weight > b.weight; });
    for(const auto& e : edges) edgeIndices.insert(edgeIndices.end(), {e.from, e.to});
    std::vector<double> cams(n * 13, 0.0);
    std::int32_t status = 0;
    check(dai_estimate_cameras(static_cast<std::int32_t>(n),
                               sizes.data(),
                               kpOffsets.data(),
                               kp.data(),
                               h.data(),
                               hasH.data(),
                               inliers.data(),
                               confidence.data(),
                               mOffsets.data(),
                               matches.data(),
                               mask.data(),
                               static_cast<std::int32_t>(edges.size()),
                               edgeIndices.data(),
                               config.panoConfidenceThreshold,
                               config.waveCorrectHorizontal ? 1 : 0,
                               cams.data(),
                               &status),
          "estimateTransform");
    if(status != 0) {
        result.status = EstimateStatus::AdjustFailed;
        return;
    }
    result.cameras.resize(n);
    for(std::size_t i = 0; i < n; ++i) {
        const double* c = &cams[i * 13];
        auto& cam = result.cameras[i];
        cam.focal = c[0];
        cam.aspect = c[1];
        cam.ppx = c[2];
        cam.ppy = c[3];
        std::array<double, 9> r{};
        std::copy(c + 4, c + 13, r.begin());
        cam.R = Mat3(r);
    }
    result.warpedImageScale = warpedImageScale(result.cameras);
    result.status = EstimateStatus::Ok;
}

std::vector<int> leaveBiggestComponent(const std::vector<ImageMatches>& pairwise, int n, double threshold) {
    std::vector<double> confidence(pairwise.size());
    for(std::size_t k = 0; k < pairwise.size(); ++k) confidence[k] = pairwise[k].confidence;
    std::vector<std::int32_t> indices(static_cast<std::size_t>(n), 0);
    std::int32_t kept = 0;
    check(dai_estimate_component(n, confidence.data(), static_cast<float>(threshold), indices.data(), &kept), "estimateTransform");
    indices.resize(static_cast<std::size_t>(kept));
    return std::vector<int>(indices.begin(), indices.end());
}

std::vector<ImageMatches> pairwiseMatches(const std::vector<ImageFeatures>& features, const std::vector<std::vector<Match>>& rawMatches) {
    const auto pairs = nearPairs(features);
    if(rawMatches.size() != pairs.size()) throw std::runtime_error("dai::imgproc::estimateTransform: one match list for each near pair is needed");
    const auto n = features.size();
    std::vector<ImageMatches> pairwise(n * n);
    std::vector<const ImageFeatures*> all;
    for(const auto& f : features) all.push_back(&f);
    auto matched = matchAll(all, pairs, rawMatches);
    for(std::size_t k = 0; k < pairs.size(); ++k) {
        const auto i = static_cast<std::size_t>(pairs[k].first), j = static_cast<std::size_t>(pairs[k].second);
        pairwise[j * n + i] = dual(matched[k]);
        pairwise[i * n + j] = std::move(matched[k]);
    }
    return pairwise;
}
}  // namespace

Mat3 CameraParams::K() const {
    Mat3 k = Mat3::identity();
    k(0, 0) = focal;
    k(0, 2) = ppx;
    k(1, 1) = focal * aspect;
    k(1, 2) = ppy;
    return k;
}

float warpedImageScale(const std::vector<CameraParams>& cameras) {
    if(cameras.empty()) throw std::runtime_error("dai::imgproc::warpedImageScale: no camera");
    std::vector<double> focals;
    for(const auto& c : cameras) focals.push_back(c.focal);
    std::sort(focals.begin(), focals.end());
    const auto m = focals.size() / 2;
    if(focals.size() % 2 == 1) return static_cast<float>(focals[m]);
    return static_cast<float>(focals[m - 1] + focals[m]) * 0.5f;
}

RegistrationScales registrationScales(Size firstImage, const EstimateConfig& config) {
    RegistrationScales s;
    const double area = static_cast<double>(firstImage.width * firstImage.height);
    s.workScale = config.registrationResolution < 0 ? 1.0 : std::min(1.0, std::sqrt(config.registrationResolution * 1e6 / area));
    s.seamScale = std::min(1.0, std::sqrt(config.seamEstimationResolution * 1e6 / area));
    return s;
}

std::vector<std::pair<int, int>> nearPairs(const std::vector<ImageFeatures>& features) {
    std::vector<std::pair<int, int>> pairs;
    const int n = static_cast<int>(features.size());
    for(int i = 0; i < n - 1; ++i)
        for(int j = i + 1; j < n; ++j)
            if(!features[static_cast<std::size_t>(i)].keypoints.empty() && !features[static_cast<std::size_t>(j)].keypoints.empty()) pairs.emplace_back(i, j);
    return pairs;
}

EstimateResult estimateTransform(const std::vector<ImageFeatures>& features, const std::vector<std::vector<Match>>& rawMatches, const EstimateConfig& config) {
    EstimateResult result;
    if(features.size() < 2) return result;
    auto pairwise = pairwiseMatches(features, rawMatches);
    const int n = static_cast<int>(features.size());
    for(int i = 0; i < n - 1; ++i)
        for(int j = i + 1; j < n; ++j)
            result.score += pairScore(pairwise[static_cast<std::size_t>(i) * static_cast<std::size_t>(n) + static_cast<std::size_t>(j)]);
    result.component = leaveBiggestComponent(pairwise, n, config.panoConfidenceThreshold);
    std::vector<const ImageFeatures*> kept;
    for(int i : result.component) kept.push_back(&features[static_cast<std::size_t>(i)]);
    if(kept.size() != features.size()) {
        const auto m = kept.size();
        std::vector<ImageMatches> subset;
        subset.reserve(m * m);
        for(std::size_t a = 0; a < m; ++a)
            for(std::size_t b = 0; b < m; ++b)
                subset.push_back(pairwise[static_cast<std::size_t>(result.component[a]) * features.size() + static_cast<std::size_t>(result.component[b])]);
        pairwise = std::move(subset);
    }
    if(kept.size() < 2) {
        result.status = EstimateStatus::NeedMoreImages;
        return result;
    }
    estimateCameras(kept, pairwise, config, result);
    return result;
}
}  // namespace imgproc
}  // namespace dai
