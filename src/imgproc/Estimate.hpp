#pragma once

#include <array>
#include <cstdint>
#include <utility>
#include <vector>

#include "imgproc/Features.hpp"
#include "imgproc/Geometry.hpp"

namespace dai {
namespace imgproc {
struct CameraParams {
    double focal = 1.0;
    double aspect = 1.0;
    double ppx = 0.0;
    double ppy = 0.0;
    Mat3 R = Mat3::identity();
    std::array<double, 3> t{0.0, 0.0, 0.0};

    Mat3 K() const;
};

enum class EstimateStatus : int { Ok = 0, NeedMoreImages = 1, HomographyFailed = 2, AdjustFailed = 3 };

struct EstimateConfig {
    double registrationResolution = 0.6;
    double seamEstimationResolution = 0.1;
    double panoConfidenceThreshold = 1.0;
    bool waveCorrectHorizontal = true;
};

struct RegistrationScales {
    double workScale = 1.0;
    double seamScale = 1.0;
};

struct EstimateResult {
    EstimateStatus status = EstimateStatus::NeedMoreImages;
    std::vector<int> component;
    std::vector<CameraParams> cameras;
    float warpedImageScale = 1.0f;
    double score = 0.0;
};

RegistrationScales registrationScales(Size firstImage, const EstimateConfig& config);

float warpedImageScale(const std::vector<CameraParams>& cameras);

std::vector<std::pair<int, int>> nearPairs(const std::vector<ImageFeatures>& features);

EstimateResult estimateTransform(const std::vector<ImageFeatures>& features, const std::vector<std::vector<Match>>& rawMatches, const EstimateConfig& config);
}  // namespace imgproc
}  // namespace dai
