#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "beta/utilities/Classification/ClassificationUtils.hpp"

namespace dai {
namespace beta {
namespace utilities {
namespace RFDETRUtils {

struct RfDetrDetections {
    std::vector<std::array<float, 4>> bboxes;
    std::vector<float> scores;
    std::vector<std::uint32_t> labels;
    std::vector<std::string> labelNames;
    std::vector<std::uint8_t> segmentationMask;
    std::size_t maskWidth = 0;
    std::size_t maskHeight = 0;
    std::size_t ignoredInstances = 0;
};

RfDetrDetections computeRfDetrDetections(const ClassificationUtils::ShapedTensorData& boxesTensor,
                                         const ClassificationUtils::ShapedTensorData& logitsTensor,
                                         const std::optional<ClassificationUtils::ShapedTensorData>& masksTensor,
                                         float confThreshold,
                                         int maxDetections,
                                         const std::vector<std::string>& labelNames,
                                         float maskConf,
                                         const std::optional<std::pair<std::uint32_t, std::uint32_t>>& inputSize);

}  // namespace RFDETRUtils
}  // namespace utilities
}  // namespace beta
}  // namespace dai
