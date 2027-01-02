// This file contains utility functions for decoding the output of the YuNet face detection
// model.
//
// This file contains code that is based on or directly taken from a public GitHub repository:
// https://github.com/Kazuhito00/YuNet-ONNX-TFLite-Sample
//
// Original code author(s): Kazuhito00
//
// License: Apache License 2.0
//
// Copyright (c) [2021] [Kazuhito00]

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dai {
namespace beta {
namespace utilities {
namespace YuNetUtils {

constexpr std::size_t NUM_KEYPOINTS = 5;

constexpr std::size_t LOC_VALUES_PER_ANCHOR = 4 + 2 * NUM_KEYPOINTS;  // 2 center offsets, 2 size values, then NUM_KEYPOINTS (x, y) keypoint offsets

constexpr std::size_t CONF_VALUES_PER_ANCHOR = 2;

constexpr std::size_t IOU_VALUES_PER_ANCHOR = 1;

struct YuNetDetections {
    std::vector<std::array<float, 4>> bboxes;
    std::vector<float> scores;
    std::vector<std::vector<std::array<float, 2>>> keypoints;
};

std::vector<std::array<float, 4>> generateAnchors(std::uint32_t inputWidth, std::uint32_t inputHeight);  // From github.com/Kazuhito00/YuNet-ONNX-TFLite-Sample

YuNetDetections computeYuNetDetections(const std::vector<float>& loc,
                                       const std::vector<float>& conf,
                                       const std::vector<float>& iou,
                                       const std::vector<std::array<float, 4>>& anchors,
                                       std::uint32_t inputWidth,
                                       std::uint32_t inputHeight,
                                       float confThreshold,
                                       float iouThreshold,
                                       int maxDetections);

}  // namespace YuNetUtils
}  // namespace utilities
}  // namespace beta
}  // namespace dai
