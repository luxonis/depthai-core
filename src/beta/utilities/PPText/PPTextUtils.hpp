#pragma once  // Ported from depthai-nodes utils/ppdet.py and utils/bbox_format_converters.py

#include <array>
#include <cstddef>
#include <vector>

namespace dai {
namespace beta {
namespace utilities {
namespace PPTextUtils {

struct PPTextDetections {
    std::vector<std::array<float, 4>> bboxes;
    std::vector<float> angles;
    std::vector<float> scores;
};

PPTextDetections parsePaddleDetectionOutputs(
    const std::vector<float>& predictions, const std::vector<std::size_t>& dims, float maskThreshold, float bboxThreshold, int maxDetections);

}  // namespace PPTextUtils
}  // namespace utilities
}  // namespace beta
}  // namespace dai
