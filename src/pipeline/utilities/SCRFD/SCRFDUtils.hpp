#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/SCRFDParserConfig.hpp"
#include "depthai/properties/SCRFDParserProperties.hpp"

namespace dai {
namespace utilities {
namespace SCRFDUtils {

constexpr std::size_t NUM_KEYPOINTS = 5;

constexpr std::size_t KPS_VALUES_PER_ANCHOR = 2 * NUM_KEYPOINTS;

constexpr std::size_t BBOX_VALUES_PER_ANCHOR = 4;

struct Candidate {
    float score;
    std::array<float, BBOX_VALUES_PER_ANCHOR> box;
    std::array<float, KPS_VALUES_PER_ANCHOR> keypoints;
};

std::size_t anchorCount(std::int64_t stride, const SCRFDParserProperties& properties);

template <typename Scores, typename Values>
void appendCandidates(const Scores& scores,
                      const Values& bboxes,
                      const Values& kps,
                      std::size_t count,
                      std::int64_t stride,
                      const SCRFDParserProperties& properties,
                      float threshold,
                      std::vector<Candidate>& candidates) {
    const std::size_t anchorsPerCell = properties.numAnchors > 1 ? static_cast<std::size_t>(properties.numAnchors) : 1;
    const std::size_t gridWidth = properties.inputSize.first / static_cast<std::size_t>(stride);
    const auto strideF = static_cast<float>(stride);
    for(std::size_t i = 0; i < count; i++) {
        const float score = scores[i];
        if(!(score >= threshold)) {
            continue;
        }
        const std::size_t cell = i / anchorsPerCell;
        const std::size_t row = cell / gridWidth;
        const float centerX = static_cast<float>(cell % gridWidth) * strideF;
        const float centerY = static_cast<float>(row) * strideF;
        const std::size_t box = i * BBOX_VALUES_PER_ANCHOR;
        const std::size_t points = i * KPS_VALUES_PER_ANCHOR;
        Candidate candidate{};
        candidate.score = score;
        candidate.box = {
            centerX - bboxes[box] * strideF, centerY - bboxes[box + 1] * strideF, centerX + bboxes[box + 2] * strideF, centerY + bboxes[box + 3] * strideF};
        for(std::size_t k = 0; k < KPS_VALUES_PER_ANCHOR; k += 2) {
            candidate.keypoints[k] = centerX + kps[points + k] * strideF;
            candidate.keypoints[k + 1] = centerY + kps[points + k + 1] * strideF;
        }
        candidates.push_back(candidate);
    }
}

std::vector<ImgDetection> selectDetections(const std::vector<Candidate>& candidates,
                                           const SCRFDParserProperties& properties,
                                           const SCRFDParserConfig& config,
                                           unsigned int frameWidth,
                                           unsigned int frameHeight);

}  // namespace SCRFDUtils
}  // namespace utilities
}  // namespace dai
