#pragma once

#include <spdlog/async_logger.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

#include "FeatureTracker.hpp"
#include "FeatureTrackerAccel.hpp"
#include "depthai/pipeline/datatype/FeatureTrackerConfig.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/TrackedFeatures.hpp"

namespace dai {
namespace gate {

inline void addMoreFeaturesToPreviousFrame(std::map<TrackedPoint, uint32_t>& detectedFeaturesInPreviousFrame,
                                           const CornerDetector& cornerDetector,
                                           uint32_t limit,
                                           uint32_t& featureId,
                                           std::shared_ptr<spdlog::async_logger> logger,
                                           int maxNumberOfFeatures,
                                           float minimumDistanceBetweenFeatures) {
    if(maxNumberOfFeatures <= 0) {
        return;
    }
    const size_t featurePoolLimit = 8 * static_cast<size_t>(maxNumberOfFeatures);
    std::map<TrackedPoint, uint32_t> valuesToBeAdded{};
    const FeaturePoint* points = cornerDetector.points();
    for(size_t i = 0; i < cornerDetector.numPoints(); i++) {
        if(detectedFeaturesInPreviousFrame.size() + valuesToBeAdded.size() > featurePoolLimit) {
            logger->trace("Too many features detected!");
            logger->trace("maxNumberOfFeatures: {}", maxNumberOfFeatures);
            return;
        }

        auto current = points[i];
        uint32_t harrisScore = current.score & FeaturePoint::HARRIS_SCORE_MASK;  // last 28 bits

        if(harrisScore > limit) {
            TrackedPoint trackedPoint(current.x, current.y, harrisScore, 0, 0);

            if(detectedFeaturesInPreviousFrame.find(trackedPoint) == detectedFeaturesInPreviousFrame.end()) {
                bool addThisPoint = true;
                for(const auto& [existing, second] : detectedFeaturesInPreviousFrame) {
                    TrackedPoint other(existing.x, existing.y, 0, 0, 0);

                    if(trackedPoint.distance(other) < minimumDistanceBetweenFeatures) {
                        addThisPoint = false;
                        break;
                    }
                }
                if(addThisPoint) {
                    featureId++;
                    valuesToBeAdded[trackedPoint] = featureId;
                }
            }
        }
    }

    for(const auto& [first, second] : valuesToBeAdded) {
        detectedFeaturesInPreviousFrame[first] = second;
    }
}

inline void detectFeaturesInCurrentFrame(const CornerDetector& cornerDetector,
                                         const uint32_t limit,
                                         uint32_t& featureId,
                                         const std::shared_ptr<spdlog::async_logger> logger,
                                         const int maxNumberOfFeatures,
                                         std::shared_ptr<dai::TrackedFeatures> outFeatures) {
    if(maxNumberOfFeatures <= 0) {
        return;
    }
    const size_t maxFeatures = static_cast<size_t>(maxNumberOfFeatures);
    outFeatures->trackedFeatures.reserve(maxFeatures);

    const FeaturePoint* points = cornerDetector.points();

    for(size_t i = 0; i < cornerDetector.numPoints(); i++) {
        const auto& current = points[i];

        uint32_t harrisScore = current.score & FeaturePoint::HARRIS_SCORE_MASK;  // last 28 bits

        if(harrisScore > limit) {
            dai::TrackedFeature feature{
                {static_cast<float>(current.x), static_cast<float>(current.y)}, featureId, 0, static_cast<float>(current.score), static_cast<float>(0)};

            outFeatures->trackedFeatures.push_back(feature);
            featureId++;

            if(outFeatures->trackedFeatures.size() >= maxFeatures) {
                logger->trace("Too many features detected DCM!");
                return;
            }
        }
    }
}

inline std::map<TrackedPoint, uint32_t> reidentifyUsingDenseOpticalFlow(const std::map<TrackedPoint, uint32_t>& detectedFeaturesInPreviousFrame,
                                                                        const OpticalFlow& opticalFlow,
                                                                        uint32_t width,
                                                                        uint32_t height,
                                                                        std::shared_ptr<spdlog::async_logger> logger,
                                                                        int maxNumberOfFeatures,
                                                                        int confidenceThreshold) {
    (void)logger;
    std::map<TrackedPoint, uint32_t> reidintifiedFeaturesInCurrentFrame;
    if(width == 0 || height == 0 || maxNumberOfFeatures <= 0) {
        return reidintifiedFeaturesInCurrentFrame;
    }

    const int16_t* pFwdMvMap = opticalFlow.forwardMotionVectors();
    const int16_t* pBwdMvMap = opticalFlow.backwardMotionVectors();
    const uint8_t* pConfMap = opticalFlow.confidenceMap();
    if(pFwdMvMap == nullptr || pBwdMvMap == nullptr || pConfMap == nullptr) {
        return reidintifiedFeaturesInCurrentFrame;
    }

    const size_t maxFeatures = static_cast<size_t>(maxNumberOfFeatures);
    for(const auto& [current, second] : detectedFeaturesInPreviousFrame) {
        if(current.x >= width || current.y >= height) {
            continue;
        }
        uint32_t positionConfidence = current.y * width + current.x;
        uint32_t positionX = positionConfidence * 2;
        uint32_t positionY = positionX + 1;

        uint8_t confidence = pConfMap[positionConfidence];

        int16_t xMoveFwd = pFwdMvMap[positionX];
        int16_t yMoveFwd = pFwdMvMap[positionY];
        int16_t xMoveFwdShift = xMoveFwd >> 4;
        int16_t yMoveFwdShift = yMoveFwd >> 4;

        int16_t xMoveBwd = pBwdMvMap[positionX];
        int16_t yMoveBwd = pBwdMvMap[positionY];
        int16_t xMoveBwdShift = xMoveBwd >> 4;
        int16_t yMoveBwdShift = yMoveBwd >> 4;

        if(confidence >= confidenceThreshold) {
            if((std::abs(xMoveFwdShift + xMoveBwdShift) <= 5) && (std::abs(yMoveFwdShift + yMoveBwdShift) <= 5)) {
                TrackedPoint trackedPoint;

                int x = current.x;
                int y = current.y;

                x += xMoveFwdShift;
                y += yMoveFwdShift;

                x = std::min(x, static_cast<int>(width - 1));
                y = std::min(y, static_cast<int>(height - 1));

                x = std::max(x, 0);
                y = std::max(y, 0);

                trackedPoint.x = static_cast<uint16_t>(x);
                trackedPoint.y = static_cast<uint16_t>(y);
                trackedPoint.age = current.age + 1;
                trackedPoint.score = current.score;
                trackedPoint.confidence = confidence;

                reidintifiedFeaturesInCurrentFrame[trackedPoint] = second;

                if(reidintifiedFeaturesInCurrentFrame.size() >= maxFeatures) {
                    return reidintifiedFeaturesInCurrentFrame;
                }
            }
        }
    }

    return reidintifiedFeaturesInCurrentFrame;
}

inline std::vector<DescriptorSearchPosition> convertFpxToDcmFeaturePositions(const std::vector<dai::TrackedFeature>& trackedFeatures,
                                                                             bool lpfOn,
                                                                             uint16_t height,
                                                                             uint16_t width) {
    if(height == 0 || width == 0) {
        return {};
    }
    const size_t numPositions = std::min<size_t>(trackedFeatures.size(), DescriptorCalculator::MAX_POINTS);
    std::vector<DescriptorSearchPosition> dcmSearchPositions(numPositions);

    const uint32_t offset = lpfOn ? 20u : 18u;
    const uint32_t unit = 1u;
    const uint32_t maxX = static_cast<uint32_t>(width) - unit;
    const uint32_t maxY = static_cast<uint32_t>(height) - unit;

    for(size_t i = 0; i < numPositions; i++) {
        const uint32_t x = static_cast<uint32_t>(std::max(0.0f, trackedFeatures[i].position.x)) + offset;
        const uint32_t y = static_cast<uint32_t>(std::max(0.0f, trackedFeatures[i].position.y)) + offset;
        dcmSearchPositions[i].x = static_cast<uint16_t>(std::min(x, maxX));
        dcmSearchPositions[i].y = static_cast<uint16_t>(std::min(y, maxY));
    }

    return dcmSearchPositions;
}

inline void calculateOrbDescriptors(std::shared_ptr<dai::ImgFrame> inImageCurrentFrame,
                                    DescriptorCalculator& descriptorCalculator,
                                    std::shared_ptr<dai::TrackedFeatures> outFeatures) {
    std::vector<DescriptorSearchPosition> positionsInCurrentFrame = convertFpxToDcmFeaturePositions(outFeatures->trackedFeatures,
                                                                                                    descriptorCalculator.descriptorLowPassFilter(),
                                                                                                    static_cast<uint16_t>(inImageCurrentFrame->getHeight()),
                                                                                                    static_cast<uint16_t>(inImageCurrentFrame->getWidth()));
    if(positionsInCurrentFrame.empty()) {
        return;
    }

    descriptorCalculator.setNumPoints(positionsInCurrentFrame.size());
    descriptorCalculator.Config();

    descriptorCalculator.Run(inImageCurrentFrame, positionsInCurrentFrame);

    const uint8_t* descData = descriptorCalculator.descriptors();

    const size_t numDescriptors = std::min(outFeatures->trackedFeatures.size(), positionsInCurrentFrame.size());
    for(size_t i = 0; i < numDescriptors; i++) {
        for(size_t j = 0; j < dai::gate::FeatureTracker::DESCRIPTOR_SIZE; j++) {
            outFeatures->trackedFeatures[i].descriptor[j] = *descData;
            descData++;
        }
    }
}

inline void extractFeatures(const std::map<TrackedPoint, uint32_t>& detectedFeatures,
                            std::shared_ptr<dai::TrackedFeatures> outFeatures,
                            size_t maxNumberOfFeatures) {
    const size_t count = std::min(detectedFeatures.size(), maxNumberOfFeatures);
    outFeatures->trackedFeatures.reserve(count);

    for(const auto& [trackedPoint, featureId] : detectedFeatures) {
        if(outFeatures->trackedFeatures.size() >= count) {
            break;
        }
        dai::TrackedFeature feature{{static_cast<float>(trackedPoint.x), static_cast<float>(trackedPoint.y)},
                                    featureId,
                                    trackedPoint.age,
                                    static_cast<float>(trackedPoint.score),
                                    static_cast<float>(trackedPoint.confidence)};

        outFeatures->trackedFeatures.push_back(feature);
    }
}

inline void printConfig(const dai::FeatureTrackerConfig& latestConfig, std::shared_ptr<spdlog::async_logger> logger) {
    logger->debug("InitialConfig for motionEstimator enable: {}", static_cast<int>(latestConfig.motionEstimator.enable));
    logger->debug("InitialConfig for cornerDetector type: {}", static_cast<int>(latestConfig.cornerDetector.type));
    logger->debug("InitialConfig for cornerDetector numMaxFeatures: {}", latestConfig.cornerDetector.numMaxFeatures);
    logger->debug("InitialConfig for cornerDetector thresholds.harrisScore to: {}", latestConfig.cornerDetector.thresholds.initialValue);
}

}  // namespace gate
}  // namespace dai
