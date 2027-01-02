#include "pipeline/utilities/SCRFD/SCRFDUtils.hpp"

#include <algorithm>
#include <stdexcept>
#include <string>

#include "depthai/common/Keypoint.hpp"
#include "depthai/common/Point2f.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/common/RotatedRect.hpp"
#include "depthai/common/Size2f.hpp"
#include "utility/NumpyArgsort.hpp"

namespace dai {
namespace utilities {
namespace SCRFDUtils {

namespace {

inline float npMaximum(float a, float b) {
    if(a != a) {
        return a;
    }
    if(b != b) {
        return b;
    }
    return a > b ? a : b;
}

inline float npMinimum(float a, float b) {
    if(a != a) {
        return a;
    }
    if(b != b) {
        return b;
    }
    return a < b ? a : b;
}

inline double clip01(double value) {
    return std::min(std::max(value, 0.0), 1.0);
}

std::vector<std::int64_t> descendingOrder(const std::vector<float>& values) {
    std::vector<std::int64_t> order = utility::argsortAscending(values);
    std::reverse(order.begin(), order.end());
    return order;
}

std::vector<std::size_t> suppressOverlaps(const std::vector<Candidate>& candidates, float iouThreshold, std::size_t maxDetections) {
    std::vector<float> scores(candidates.size());
    for(std::size_t i = 0; i < candidates.size(); i++) {
        scores[i] = candidates[i].score;
    }
    const std::vector<std::int64_t> byScore = descendingOrder(scores);
    std::vector<float> sortedScores(byScore.size());
    for(std::size_t k = 0; k < byScore.size(); k++) {
        sortedScores[k] = scores[byScore[k]];
    }
    const std::vector<std::int64_t> sortedOrder = descendingOrder(sortedScores);

    std::vector<std::size_t> order(sortedOrder.size());
    std::vector<float> areas(candidates.size());
    for(std::size_t k = 0; k < sortedOrder.size(); k++) {
        order[k] = static_cast<std::size_t>(byScore[sortedOrder[k]]);
    }
    for(std::size_t i = 0; i < candidates.size(); i++) {
        const auto& b = candidates[i].box;
        areas[i] = (b[2] - b[0] + 1.0f) * (b[3] - b[1] + 1.0f);
    }

    std::vector<std::size_t> keep;
    while(!order.empty() && keep.size() < maxDetections) {
        const std::size_t i = order.front();
        const auto& bi = candidates[i].box;
        keep.push_back(i);

        std::size_t remaining = 0;
        for(std::size_t k = 1; k < order.size(); k++) {
            const std::size_t j = order[k];
            const auto& bj = candidates[j].box;
            const float xx1 = npMaximum(bi[0], bj[0]);
            const float yy1 = npMaximum(bi[1], bj[1]);
            const float xx2 = npMinimum(bi[2], bj[2]);
            const float yy2 = npMinimum(bi[3], bj[3]);

            const float w = npMaximum(0.0f, xx2 - xx1 + 1.0f);
            const float h = npMaximum(0.0f, yy2 - yy1 + 1.0f);
            const float inter = w * h;
            const float ovr = inter / (areas[i] + areas[j] - inter);

            if(ovr <= iouThreshold) {
                order[remaining++] = j;
            }
        }
        order.resize(remaining);
    }
    return keep;
}

}  // namespace

std::size_t anchorCount(std::int64_t stride, const SCRFDParserProperties& properties) {
    const std::int64_t gridHeight = static_cast<std::int64_t>(properties.inputSize.second) / stride;
    const std::int64_t gridWidth = static_cast<std::int64_t>(properties.inputSize.first) / stride;
    return static_cast<std::size_t>(gridHeight * gridWidth * (properties.numAnchors > 1 ? properties.numAnchors : 1));
}

std::vector<ImgDetection> selectDetections(const std::vector<Candidate>& candidates,
                                           const SCRFDParserProperties& properties,
                                           const SCRFDParserConfig& config,
                                           unsigned int frameWidth,
                                           unsigned int frameHeight) {
    const double width = static_cast<double>(properties.inputSize.first);
    const double height = static_cast<double>(properties.inputSize.second);
    const std::string labelName = properties.labelNames.empty() ? std::string() : properties.labelNames.front();

    std::vector<ImgDetection> detections;
    for(const std::size_t index : suppressOverlaps(candidates, config.iouThreshold, static_cast<std::size_t>(config.maxDetections))) {
        const Candidate& candidate = candidates[index];
        const double x1 = clip01(static_cast<double>(candidate.box[0]) / width);
        const double y1 = clip01(static_cast<double>(candidate.box[1]) / height);
        const double x2 = clip01(static_cast<double>(candidate.box[2]) / width);
        const double y2 = clip01(static_cast<double>(candidate.box[3]) / height);
        if(!(x1 <= x2 && y1 <= y2)) {
            throw std::runtime_error("Bounding box coordinates must be in the format [x_min, y_min, x_max, y_max].");
        }

        const RotatedRect box(Point2f(static_cast<float>(clip01((x1 + x2) / 2.0)), static_cast<float>(clip01((y1 + y2) / 2.0)), true),
                              Size2f(static_cast<float>(clip01(x2 - x1)), static_cast<float>(clip01(y2 - y1)), true),
                              0.0f);
        ImgDetection detection;
        if(frameWidth != 0 && frameHeight != 0) {
            detection.setBoundingBox(box, frameWidth, frameHeight);
        } else {
            detection.setBoundingBox(box);
        }
        detection.confidence = candidate.score;
        detection.labelName = labelName;

        std::vector<Keypoint> keypoints;
        keypoints.reserve(NUM_KEYPOINTS);
        for(std::size_t k = 0; k < KPS_VALUES_PER_ANCHOR; k += 2) {
            keypoints.emplace_back(Point3f(static_cast<float>(clip01(static_cast<double>(candidate.keypoints[k]) / width)),
                                           static_cast<float>(clip01(static_cast<double>(candidate.keypoints[k + 1]) / height)),
                                           0.0f),
                                   -1.0f);
        }
        detection.setKeypoints(keypoints);
        detections.push_back(std::move(detection));
    }
    return detections;
}

}  // namespace SCRFDUtils
}  // namespace utilities
}  // namespace dai
