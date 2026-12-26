#include "depthai/pipeline/node/SpatialLocationCalculator.hpp"

#include <chrono>
#include <utility>

#include "depthai/depthai.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/SpatialLocationCalculator/SpatialUtils.hpp"

namespace dai {
namespace node {

namespace {

constexpr auto MAX_AGE_WITH_SHARED_CLOCK = std::chrono::seconds(1);

struct InputTiming {
    std::chrono::steady_clock::time_point timestamp{};
    std::chrono::steady_clock::duration period{0};

    void update(const Buffer& message) {
        const auto previous = std::exchange(timestamp, message.getTimestampDevice());
        period = previous == std::chrono::steady_clock::time_point{} ? std::chrono::steady_clock::duration{0} : timestamp - previous;
    }

    bool isBehind(const InputTiming& other) const {
        const auto age = other.timestamp - timestamp;
        return period.count() > 0 && age > period * 3 / 4 && age < MAX_AGE_WITH_SHARED_CLOCK;
    }
};

}  // namespace

SpatialLocationCalculator::Properties& SpatialLocationCalculator::getProperties() {
    properties.roiConfig = *initialConfig;
    return properties;
}

void SpatialLocationCalculator::setRunOnHost(bool runOnHost) {
    runOnHostVar = runOnHost;
}

bool SpatialLocationCalculator::runOnHost() const {
    return runOnHostVar;
}

void SpatialLocationCalculator::run() {
    auto& logger = ThreadedNode::pimpl->logger;
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");

    bool inputConfigSync = inputConfig.getWaitForMessage();
    if(!calculationConfig) {
        calculationConfig = initialConfig;
    }

    using std::chrono::duration_cast;
    using std::chrono::high_resolution_clock;
    using std::chrono::microseconds;
    using std::chrono::steady_clock;

    const auto isValidDepth = [&logger](const std::shared_ptr<ImgFrame>& depth) {
        if(depth == nullptr) {
            logger->warn("Invalid input depth. Skipping frame.");
            return false;
        }
        if(depth->getType() != dai::ImgFrame::Type::RAW16) {
            logger->warn("Invalid frame type for depth image. Depth image must be RAW16 type, got {}", static_cast<int>(depth->getType()));
            return false;
        }
        return true;
    };
    InputTiming depthTiming, detectionsTiming;

    while(mainLoop()) {
        std::shared_ptr<ImgFrame> imgFrame;
        auto outputSpatialImgDetections = std::make_shared<dai::SpatialImgDetections>();
        std::shared_ptr<dai::ImgDetections> imgDetections = nullptr;

        auto tAbsoluteBeginning = steady_clock::now();
        {
            bool hasConfig = false;
            std::shared_ptr<SpatialLocationCalculatorConfig> config;
            auto blockEvent = this->inputBlockEvent();
            if(inputConfigSync) {
                config = inputConfig.get<dai::SpatialLocationCalculatorConfig>();
                if(config == nullptr) {
                    logger->critical("Invalid input config.");
                } else {
                    hasConfig = true;
                }
            } else {
                auto tmpConfig = inputConfig.tryGet<dai::SpatialLocationCalculatorConfig>();
                if(tmpConfig != nullptr) {
                    config = tmpConfig;
                    hasConfig = true;
                }
            }
            if(hasConfig) {
                calculationConfig = config;
            }

            imgFrame = inputDepth.get<dai::ImgFrame>();
            if(!isValidDepth(imgFrame)) continue;
            if(inputDetections.isConnected()) {  // detections are connected and need to be processed
                imgDetections = inputDetections.get<dai::ImgDetections>();
                if(imgDetections != nullptr && calculationConfig->getConfigData().empty()) {
                    depthTiming.update(*imgFrame);
                    detectionsTiming.update(*imgDetections);
                    while(imgDetections != nullptr) {
                        if(detectionsTiming.isBehind(depthTiming)) {
                            const bool depthOfDetectionsWasDropped = !inputDepth.getBlocking() && inputDepth.getSize() + 1 >= inputDepth.getMaxSize();
                            if(depthOfDetectionsWasDropped) break;
                            imgDetections = inputDetections.get<dai::ImgDetections>();
                            if(imgDetections != nullptr) detectionsTiming.update(*imgDetections);
                        } else if(depthTiming.isBehind(detectionsTiming)) {
                            do {
                                imgFrame = inputDepth.get<dai::ImgFrame>();
                            } while(!isValidDepth(imgFrame));
                            depthTiming.update(*imgFrame);
                        } else {
                            break;
                        }
                    }
                }
            }
        }

        auto tAfterMessageBeginning = steady_clock::now();

        std::vector<SpatialLocations> spatialLocations;

        auto start = high_resolution_clock::now();
        auto outputSpatial = std::make_shared<SpatialLocationCalculatorData>();
        outputSpatial->setBufferMetadataFrom(imgFrame);
        if(calculationConfig->getConfigData().size() > 0) {
            utilities::SpatialUtils::computeSpatialData(imgFrame, calculationConfig->getConfigData(), spatialLocations, logger);
            auto stop = high_resolution_clock::now();
            auto timeToComputeSpatialData = duration_cast<microseconds>(stop - start);

            logger->trace("Time to compute spatial data: {} us", timeToComputeSpatialData.count());
            outputSpatial->spatialLocations = std::move(spatialLocations);
        }

        if(imgDetections != nullptr) {  // process imgDetections
            start = high_resolution_clock::now();
            utilities::SpatialUtils::computeSpatialDetections(*imgFrame, *calculationConfig, *imgDetections, *outputSpatialImgDetections, logger);

            auto stop = high_resolution_clock::now();
            auto timeToComputeSpatialDetections = duration_cast<microseconds>(stop - start);
            logger->trace("Time to compute spatial detections: {} us", timeToComputeSpatialDetections.count());

            if(calculationConfig->segmentationPassthrough && !imgDetections->getData().empty()) {
                outputSpatialImgDetections->data = imgDetections->data;
                outputSpatialImgDetections->segmentationMaskWidth = imgDetections->getSegmentationMaskWidth();
                outputSpatialImgDetections->segmentationMaskHeight = imgDetections->getSegmentationMaskHeight();
            }

            outputSpatialImgDetections->setBufferMetadataFrom(imgDetections);
            outputSpatialImgDetections->transformation = imgDetections->transformation;
        }

        auto tBeforeSend = steady_clock::now();
        {
            auto blockEvent = this->outputBlockEvent();

            outputDetections.send(outputSpatialImgDetections);
            out.send(outputSpatial);
            passthroughDepth.send(imgFrame);
        }
        auto tAbsoluteEnd = steady_clock::now();
        this->logTiming(logger, tAbsoluteBeginning, tAfterMessageBeginning, tBeforeSend, tAbsoluteEnd);
    }
}
}  // namespace node
}  // namespace dai
