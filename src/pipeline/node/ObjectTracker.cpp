#include "depthai/pipeline/node/ObjectTracker.hpp"

#include <algorithm>
#include <chrono>
#include <memory>
#include <stdexcept>
#include <utility>

#include "depthai/common/ImgTransformations.hpp"
#include "depthai/common/Rect.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ObjectTrackerConfig.hpp"
#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"
#include "depthai/pipeline/datatype/Tracklets.hpp"
#include "depthai/properties/ObjectTrackerProperties.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/ObjectTrackerImpl.hpp"

namespace dai {
namespace node {

void ObjectTracker::setTrackerThreshold(float threshold) {
    properties.trackerThreshold = threshold;
}

void ObjectTracker::setMaxObjectsToTrack(std::int32_t maxObjectsToTrack) {
    properties.maxObjectsToTrack = maxObjectsToTrack;
}

void ObjectTracker::setDetectionLabelsToTrack(const std::vector<std::uint32_t>& labels) {
    properties.detectionLabelsToTrack = labels;
}

void ObjectTracker::setTrackerType(TrackerType type) {
    properties.trackerType = type;
}

void ObjectTracker::setTrackerIdAssignmentPolicy(TrackerIdAssignmentPolicy type) {
    properties.trackerIdAssignmentPolicy = type;
}
void ObjectTracker::setTrackingPerClass(bool trackingPerClass) {
    properties.trackingPerClass = trackingPerClass;
}
void ObjectTracker::setOcclusionRatioThreshold(float theshold) {
    properties.occlusionRatioThreshold = theshold;
}
void ObjectTracker::setTrackletMaxLifespan(uint32_t trackletMaxLifespan) {
    properties.trackletMaxLifespan = trackletMaxLifespan;
}
void ObjectTracker::setTrackletBirthThreshold(uint32_t trackletBirthThreshold) {
    properties.trackletBirthThreshold = trackletBirthThreshold;
}
void ObjectTracker::setSpatialAssociation(bool enabled) {
    properties.spatialAssociation = enabled;
}
void ObjectTracker::setSpatialAssociationWeight(float weight) {
    properties.spatialAssociationWeight = std::clamp(weight, 0.0f, 1.0f);
}
void ObjectTracker::setSpatialDistanceThreshold(float thresholdMeters) {
    properties.spatialDistanceThreshold = std::max(thresholdMeters, 0.001f);
}
void ObjectTracker::setSpatialDepthAwareScale(float scale) {
    properties.spatialDepthAwareScale = std::max(scale, 0.0f);
}
void ObjectTracker::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

/**
 * Check if the node is set to run on host
 */
bool ObjectTracker::runOnHost() const {
    return runOnHostVar;
}

template <typename T>
bool contains(const std::vector<T>& vec, const T& el) {
    for(const auto& e : vec) {
        if(e == el) return true;
    }
    return false;
}

void ObjectTracker::run() {
    auto& logger = pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    float trackerThreshold = properties.trackerThreshold;
    std::vector<std::uint32_t> detectionLabelsToTrack = properties.detectionLabelsToTrack;
    TrackerType trackerType = properties.trackerType;

    if(trackerType != TrackerType::SHORT_TERM_IMAGELESS) {
        logger->warn("Selected tracker type is not supported, using SHORT_TERM_IMAGELESS instead");
    }

    impl::OCSTracker tracker(properties);
    // The first camera frame can have sequence zero. Its device timestamp distinguishes it
    // from a host frame with no sequence metadata.
    const auto hasSequenceMetadata = [](const Buffer& message) {
        return message.getSequenceNum() != 0 || message.getTimestampDevice() != std::chrono::steady_clock::time_point{};
    };
    std::shared_ptr<ImgFrame> pendingDetectionFrame;

    while(mainLoop()) {
        auto tAbsoluteBeginning = std::chrono::steady_clock::now();
        std::shared_ptr<ImgFrame> inputTrackerImg;
        std::shared_ptr<ImgFrame> inputDetectionImg;
        std::shared_ptr<ImgDetections> inputImgDetections;
        std::shared_ptr<SpatialImgDetections> inputSpatialImgDetections;
        std::shared_ptr<ObjectTrackerConfig> inputCfg;

        bool gotDetections = false;
        {
            auto blockEvent = this->inputBlockEvent();

            inputTrackerImg = inputTrackerFrame.get<ImgFrame>();

            auto detectionsBuffer = inputDetections.get<Buffer>();
            inputImgDetections = std::dynamic_pointer_cast<ImgDetections>(detectionsBuffer);
            inputSpatialImgDetections = std::dynamic_pointer_cast<SpatialImgDetections>(detectionsBuffer);
            if(inputImgDetections || inputSpatialImgDetections) {
                gotDetections = true;
                const auto& transform = inputImgDetections ? inputImgDetections->transformation : inputSpatialImgDetections->transformation;
                if(!transform) {
                    logger->debug("Transformation is not set for input detections, inputDetectionFrame is required");
                    inputDetectionImg = pendingDetectionFrame ? std::exchange(pendingDetectionFrame, nullptr) : inputDetectionFrame.get<ImgFrame>();
                } else if(hasSequenceMetadata(*detectionsBuffer)) {
                    // A linked detector passthrough can pin the entire camera pool. Release redundant frames
                    // without waiting. Leave unnumbered inputs alone and keep a frame sent ahead for later.
                    if(!pendingDetectionFrame) pendingDetectionFrame = inputDetectionFrame.tryGet<ImgFrame>();
                    if(pendingDetectionFrame && hasSequenceMetadata(*pendingDetectionFrame)
                       && pendingDetectionFrame->getSequenceNum() <= detectionsBuffer->getSequenceNum()) {
                        pendingDetectionFrame.reset();
                    }
                }
            } else {
                logger->error("Input detection must be either ImgDetection or SpatialImgDetection type! Skipping.");
            }
            if(inputConfig.getWaitForMessage()) {
                inputCfg = inputConfig.get<ObjectTrackerConfig>();
            } else {
                inputCfg = inputConfig.tryGet<ObjectTrackerConfig>();
            }
        }
        auto tGotInput = std::chrono::steady_clock::now();

        if(inputCfg) {
            tracker.configure(*inputCfg);
        }

        // Either update or track, not both
        if(gotDetections) {
            // TODO: sync messages (currently OK since only imageless tracker is supported)
            std::vector<impl::TrackerDetection> detections;
            std::vector<Point3f> spatialData;
            detections.reserve(inputImgDetections ? inputImgDetections->detections.size() : inputSpatialImgDetections->detections.size());
            spatialData.reserve(detections.size());

            // Only a frame used to supply the transform goes to passthroughDetectionFrame.
            const auto& detectionsOwnTransformation = inputImgDetections ? inputImgDetections->transformation : inputSpatialImgDetections->transformation;
            ImgTransformation detectionsTransformation =
                detectionsOwnTransformation.has_value() ? *detectionsOwnTransformation : inputDetectionImg->transformation;

            if(!detectionsTransformation.isValid()) {
                throw std::runtime_error("ImgTransformation must be set on either inputDetections or inputDetectionFrame");
            }

            for(size_t i = 0; i < (inputImgDetections ? inputImgDetections->detections.size() : inputSpatialImgDetections->detections.size()); ++i) {
                const auto& detection = inputImgDetections ? inputImgDetections->detections[i] : inputSpatialImgDetections->detections[i].getImgDetection();
                if(detection.confidence >= trackerThreshold && (detectionLabelsToTrack.empty() || contains(detectionLabelsToTrack, detection.label))) {
                    // Denormalize and remap the outer bounds to inputTrackerImg
                    uint32_t width = detectionsTransformation.getSize().first;
                    uint32_t height = detectionsTransformation.getSize().second;

                    const auto outer = detection.getOuterBoundingBox();
                    const bool normalized = detection.getBoundingBox().isNormalized();
                    RotatedRect detRRect{Rect{Point2f{outer[0], outer[1], normalized}, Point2f{outer[2], outer[3], normalized}, normalized}};
                    if(normalized) detRRect = detRRect.denormalize(width, height);

                    auto remapped = detectionsTransformation.remapRectTo(inputTrackerImg->transformation, detRRect);

                    const auto [minx, miny, maxx, maxy] = remapped.getOuterRect();

                    Rect roi;
                    roi.x = std::max(0.f, minx);
                    roi.y = std::max(0.f, miny);
                    roi.width = std::min(static_cast<float>(inputTrackerImg->getWidth()), maxx) - roi.x;
                    roi.height = std::min(static_cast<float>(inputTrackerImg->getHeight()), maxy) - roi.y;

                    if(roi.width > 0.f && roi.height > 0.f) {
                        detections.push_back({detection, roi});
                        if(inputSpatialImgDetections) {
                            spatialData.push_back(inputSpatialImgDetections->detections[i].spatialCoordinates);
                        } else {
                            spatialData.push_back(Point3f(0, 0, 0));  // No spatial data available
                        }
                    }
                }
            }
            if(!detections.empty() && !tracker.isInitialized()) {
                tracker.init(*inputTrackerImg, detections, spatialData);
            } else if(tracker.isInitialized()) {
                tracker.update(*inputTrackerImg, detections, spatialData);
            }
        } else if(tracker.isInitialized()) {
            tracker.track(*inputTrackerImg);
        }
        auto trackletsMsg = std::make_shared<Tracklets>();
        trackletsMsg->setBufferMetadataFrom(inputTrackerImg);
        trackletsMsg->tracklets = tracker.isInitialized() ? tracker.getTracklets() : std::vector<Tracklet>();
        // Normalize the tracklets
        for(auto& tracklet : trackletsMsg->tracklets) {
            tracklet.roi = tracklet.roi.normalize(inputTrackerImg->getWidth(), inputTrackerImg->getHeight());
        }
        trackletsMsg->transformation = inputTrackerImg->transformation;

        auto tProcessed = std::chrono::steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();

            out.send(trackletsMsg);
            passthroughTrackerFrame.send(inputTrackerImg);
            if(gotDetections) {
                passthroughDetections.send(inputImgDetections ? std::dynamic_pointer_cast<Buffer>(inputImgDetections)
                                                              : std::dynamic_pointer_cast<Buffer>(inputSpatialImgDetections));
                if(inputDetectionImg) {
                    passthroughDetectionFrame.send(inputDetectionImg);
                }
            }
        }
        auto tAbsoluteEnd = std::chrono::steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tGotInput, tProcessed, tAbsoluteEnd);
    }
}

}  // namespace node
}  // namespace dai
