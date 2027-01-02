#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

#include "depthai/beta/datatype/Keypoints.hpp"

namespace dai {
namespace beta {
namespace utilities {
namespace KeypointsUtils {

struct KeypointCoordinates {
    std::vector<float> values;
    std::size_t numCoords = 0;

    std::size_t getNumKeypoints() const {
        return numCoords == 0 ? 0 : values.size() / numCoords;
    }
};

struct HrnetKeypoints {
    KeypointCoordinates coordinates;
    std::vector<float> scores;
};

struct SuperAnimalKeypoints {
    KeypointCoordinates coordinates;
    std::vector<float> scores;
};

KeypointCoordinates computeKeypoints(std::vector<float> values, std::int64_t nKeypoints, float scaleFactor);

HrnetKeypoints computeHrnetKeypoints(const std::vector<float>& values, const std::vector<std::size_t>& dims);

SuperAnimalKeypoints computeSuperAnimalKeypoints(const std::vector<float>& values, const std::vector<std::size_t>& dims, float scaleFactor);

std::shared_ptr<Keypoints> createKeypointsMessage(const KeypointCoordinates& coordinates,
                                                  const std::optional<std::vector<float>>& scores = std::nullopt,
                                                  std::optional<float> confidenceThreshold = std::nullopt,
                                                  const std::vector<std::string>& labelNames = {},
                                                  const std::vector<Edge>& edges = {});

std::optional<float> readFloatParam(const nlohmann::json& extraParams, const char* key);

std::optional<std::vector<std::string>> readKeypointLabelsParam(const nlohmann::json& extraParams);

std::vector<Edge> readSkeletonEdgesParam(const nlohmann::json& extraParams);

}  // namespace KeypointsUtils
}  // namespace utilities
}  // namespace beta
}  // namespace dai
