#include "SpatialUtils.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

#include "common/ImgTransformations.hpp"
#include "common/Keypoint.hpp"
#include "common/Point2f.hpp"
#include "common/RotatedRect.hpp"
#include "common/Size2f.hpp"
#include "depthai/common/Point3f.hpp"
#include "depthai/common/SpatialKeypoint.hpp"
#include "depthai/pipeline/datatype/SpatialLocationCalculatorConfig.hpp"
#include "pipeline/datatype/SpatialImgDetections.hpp"

namespace dai {
namespace utilities {
namespace SpatialUtils {

namespace {

struct DepthStats {
    std::double_t sum = 0;
    std::uint16_t max = 0;
    std::uint16_t min = std::numeric_limits<std::uint16_t>::max();
    std::vector<uint16_t> validPixels;

    float calculateDepth(SpatialLocationCalculatorAlgorithm algo);
};

// Select the upper median exactly. First locate its high byte, then count only
// the low bytes in that bucket. Both passes share the same 1 KiB histogram.
uint16_t selectMedian(const std::vector<uint16_t>& pixels) {
    std::array<uint32_t, 256> counts{};
    auto rank = pixels.size() / 2;
    const auto selectByte = [&]() {
        size_t i = 0;
        while(rank >= counts[i]) {
            rank -= counts[i];
            ++i;
        }
        return i;
    };
    for(const auto px : pixels) ++counts[px >> 8];
    const auto high = static_cast<uint16_t>(selectByte());
    counts.fill(0);
    for(const auto px : pixels) {
        if((px >> 8) == high) ++counts[px & 0xFF];
    }
    return static_cast<uint16_t>((high << 8) | selectByte());
}

float DepthStats::calculateDepth(SpatialLocationCalculatorAlgorithm algo) {
    if(validPixels.empty()) {
        return 0;
    }

    float z = 0;
    size_t midIndex = validPixels.size() / 2;
    switch(algo) {
        default:
        case SpatialLocationCalculatorAlgorithm::MEDIAN:
            // For small regions partitioning costs less than initializing and scanning the histograms.
            if(validPixels.size() >= 1024) return selectMedian(validPixels);
            std::nth_element(validPixels.begin(), validPixels.begin() + midIndex, validPixels.end());
            z = validPixels[midIndex];
            break;
        case SpatialLocationCalculatorAlgorithm::AVERAGE:
            z = static_cast<float>(sum) / static_cast<float>(validPixels.size());
            break;
        case SpatialLocationCalculatorAlgorithm::MIN:
            z = min;
            break;
        case SpatialLocationCalculatorAlgorithm::MAX:
            z = max;
            break;
        case SpatialLocationCalculatorAlgorithm::MODE: {
            constexpr std::size_t MAX_HISTOGRAM_RANGE = 4096;
            uint16_t minVal = static_cast<uint16_t>(min);
            uint16_t maxVal = static_cast<uint16_t>(max);
            if(maxVal < minVal) {
                z = 0;
                break;
            }
            std::size_t valueRange = static_cast<std::size_t>(maxVal - minVal) + 1;

            if(valueRange <= MAX_HISTOGRAM_RANGE) {
                // Small range: build a dense histogram for cache-friendly mode lookup
                std::vector<uint32_t> histogram(valueRange, 0);
                for(const auto& px : validPixels) {
                    if(px < minVal || px > maxVal) {
                        continue;
                    }
                    histogram[px - minVal]++;
                }

                uint32_t maxCount = 0;
                uint16_t modeValue = minVal;
                for(std::size_t i = 0; i < histogram.size(); ++i) {
                    if(histogram[i] > maxCount) {
                        maxCount = histogram[i];
                        modeValue = static_cast<uint16_t>(minVal + i);
                    }
                }
                z = maxCount ? modeValue : 0;
            } else {
                std::sort(validPixels.begin(), validPixels.end());

                uint16_t modeValue = validPixels[0];
                uint32_t maxCount = 1;
                uint32_t currentCount = 1;

                for(std::size_t i = 1; i < validPixels.size(); ++i) {
                    if(validPixels[i] == validPixels[i - 1]) {
                        currentCount++;
                    } else {
                        if(currentCount > maxCount) {
                            maxCount = currentCount;
                            modeValue = validPixels[i - 1];
                        }
                        currentCount = 1;
                    }
                }
                if(currentCount > maxCount) {
                    modeValue = validPixels.back();
                }

                z = modeValue;
            }
            break;
        }
    }
    return z;
}

dai::Point3f calculateSpatialCoordinates(float z, const std::array<std::array<float, 3>, 3>& intrinsicMatrix, dai::Point2f center) {
    float fx = intrinsicMatrix[0][0];
    float fy = intrinsicMatrix[1][1];
    float cx = intrinsicMatrix[0][2];
    float cy = intrinsicMatrix[1][2];

    float x = (center.x - cx) * z / fx;
    float y = (center.y - cy) * z / fy;

    return dai::Point3f(x, y, z);
}

dai::Point2f clampPoint(dai::Point2f point, int width, int height) {
    float x = std::min(std::max(0.0f, point.x), static_cast<float>(width));
    float y = std::min(std::max(0.0f, point.y), static_cast<float>(height));
    return dai::Point2f(x, y);
}

std::array<int, 4> clampRectCorners(const std::array<float, 4>& bounds, int width, int height) {
    dai::Point2f clampedTopLeft = clampPoint({bounds[0], bounds[1]}, width - 1, height - 1);  // -1 to ensure start is within bounds
    dai::Point2f clampedBottomRight = clampPoint({bounds[2], bounds[3]}, width, height);

    int xstart = std::min(std::max(0, static_cast<int>(clampedTopLeft.x)), width);
    int ystart = std::min(std::max(0, static_cast<int>(clampedTopLeft.y)), height);
    int xend = std::min(std::max(0, static_cast<int>(clampedBottomRight.x)), width);
    int yend = std::min(std::max(0, static_cast<int>(clampedBottomRight.y)), height);

    return {xstart, ystart, xend, yend};
}

dai::SpatialKeypoint createSpatialKeypoint(const dai::Keypoint& keypoint, const dai::Point3f& spatialCoordinates) {
    dai::SpatialKeypoint spatialKeypoint;
    spatialKeypoint.imageCoordinates = keypoint.imageCoordinates;
    spatialKeypoint.confidence = keypoint.confidence;
    spatialKeypoint.label = keypoint.label;
    spatialKeypoint.labelName = keypoint.labelName;
    spatialKeypoint.spatialCoordinates = spatialCoordinates;
    return spatialKeypoint;
}

dai::SpatialImgDetection createSpatialDetection(const dai::ImgDetection& detection,
                                                const dai::Point3f& spatialCoordinates,
                                                const dai::ImgTransformation& detectionsTransformation) {
    dai::SpatialImgDetection spatialDetection;
    const auto size = detectionsTransformation.getSize();
    spatialDetection.setBoundingBox(detection.getBoundingBox(), static_cast<unsigned int>(size.first), static_cast<unsigned int>(size.second));
    spatialDetection.label = detection.label;
    spatialDetection.labelName = detection.labelName;
    spatialDetection.confidence = detection.confidence;
    spatialDetection.spatialCoordinates = spatialCoordinates;
    return spatialDetection;
}

dai::RotatedRect scaleRect(const dai::RotatedRect& rect, float scaleFactor) {
    dai::RotatedRect scaledRect = rect;
    scaledRect.size.width *= scaleFactor;
    scaledRect.size.height *= scaleFactor;
    return scaledRect;
}

// Reuse storage across regions within a frame. Device buffers can be uncached,
// so read contiguous parts of a sampled row in bulk instead of one load per pixel.
class DepthSampler {
    span<const uint8_t> depth;
    span<const uint8_t> alignedMask;
    std::vector<uint16_t> depthRow;
    std::vector<uint16_t> cachedDepth;
    std::vector<uint8_t> maskRow;
    DepthStats stats;

    span<const uint16_t> readDepthRow(size_t start, size_t length) {
        if(!cachedDepth.empty()) return {&cachedDepth[start], length};
        if(depthRow.size() < length) depthRow.resize(length);
        std::memcpy(depthRow.data(), depth.data() + start * sizeof(uint16_t), length * sizeof(uint16_t));
        return {depthRow.data(), length};
    }

    void collectMedianSamples(span<const uint16_t> row, SpatialLocationCalculatorConfigThresholds thresholds, int step, size_t& count) {
        // At most one value per grid point. A rejected pixel leaves its slot for
        // the next sample, avoiding a branch for each hole in the depth map.
        for(size_t x = 0; x < row.size(); x += step) {
            const auto px = row[x];
            stats.validPixels[count] = px;
            count += static_cast<size_t>(px > thresholds.lowerThreshold && px < thresholds.upperThreshold);
        }
    }

    int firstSample(int instance, span<const uint8_t> row, int step) {
        if(maskRow.size() < row.size()) maskRow.resize(row.size());
        std::memcpy(maskRow.data(), row.data(), row.size());
        int x = 0;
        while(x < static_cast<int>(row.size()) && maskRow[x] != instance) x += step;
        return x;
    }

   public:
    int width;
    int height;

    explicit DepthSampler(const dai::ImgFrame& frame, span<const uint8_t> mask = {})
        : depth(frame.data->getData()), alignedMask(mask), width(static_cast<int>(frame.getWidth())), height(static_cast<int>(frame.getHeight())) {
        const auto area = static_cast<size_t>(width) * height;
        if(depth.size() / sizeof(uint16_t) < area) {
            throw std::invalid_argument("Depth buffer is smaller than the RAW16 frame dimensions.");
        }
    }

    int getStepSize(int step, SpatialLocationCalculatorAlgorithm algo) const {
        if(step == SpatialLocationCalculatorConfigData::AUTO) {
            step = (algo == SpatialLocationCalculatorAlgorithm::MODE || algo == SpatialLocationCalculatorAlgorithm::MEDIAN) ? 2 : 1;
        }
        if(step <= 0) throw std::invalid_argument("Step size must be positive or AUTO.");
        if(step >= width / 2 || step >= height / 2) {
            throw std::invalid_argument(fmt::format(
                "Step size {} is too large for depth frame size {}x{}. It must be less than half of the depth frame dimensions.", step, width, height));
        }
        return step;
    }

    // With many overlapping boxes one bulk read can be cheaper than repeatedly
    // reading the same uncached rows. Allow two frames of row reads before
    // paying for a full-frame allocation and copy. This only changes how we read.
    void cacheIfDense(const std::vector<ImgDetection>& detections, float scale, int step) {
        const auto area = static_cast<size_t>(width) * height;
        float total = 0;
        for(const auto& detection : detections) {
            const auto size = detection.getBoundingBox().size;
            total += size.width * size.height * (size.isNormalized() ? static_cast<float>(area) : 1.F);
            if(total * scale * scale > 2.F * static_cast<float>(area) * static_cast<float>(step)) {
                cachedDepth.resize(area);
                std::memcpy(cachedDepth.data(), depth.data(), area * sizeof(uint16_t));
                break;
            }
        }
    }

    enum class Output { SUMMARY, FILTERED_MEDIAN, UNMASKED_MEDIAN };

    template <typename Accept>
    DepthStats& sample(
        const std::array<int, 4>& bounds, int step, SpatialLocationCalculatorConfigThresholds thresholds, Output output, Accept accept, int instance = 0) {
        const auto [left, top, right, bottom] = bounds;
        stats.sum = 0;
        stats.min = std::numeric_limits<uint16_t>::max();
        stats.max = 0;
        auto& pixels = stats.validPixels;
        if(right <= left || bottom <= top) {
            pixels.clear();
            return stats;
        }
        const int length = right - left;
        const auto cols = static_cast<size_t>((length + step - 1) / step);
        pixels.resize(cols * ((bottom - top + step - 1) / step));
        size_t count = 0;
        for(int y = top; y < bottom; y += step) {
            const size_t start = static_cast<size_t>(y) * width + left;
            // Keep the grid anchored at the ROI origin. Sparse masks often exclude entire rows.
            const int first = alignedMask.empty() ? 0 : firstSample(instance, alignedMask.subspan(start, length), step);
            if(first >= length) continue;
            const auto row = readDepthRow(start, length);
            if(output == Output::UNMASKED_MEDIAN) {
                collectMedianSamples(row, thresholds, step, count);
                continue;
            }
            for(int x = first; x < length; x += step) {
                if((!alignedMask.empty() && maskRow[x] != instance) || !accept(left + x, y)) continue;
                const auto px = row[x];
                if(px <= thresholds.lowerThreshold || px >= thresholds.upperThreshold) continue;
                pixels[count++] = px;
                if(output == Output::SUMMARY) {
                    stats.sum += px;
                    stats.min = std::min(stats.min, px);
                    stats.max = std::max(stats.max, px);
                }
            }
        }
        pixels.resize(count);
        return stats;
    }
};

}  // namespace

void computeSpatialData(const std::shared_ptr<const dai::ImgFrame>& depthFrame,
                        const std::vector<dai::SpatialLocationCalculatorConfigData>& configDataVec,
                        std::vector<dai::SpatialLocations>& spatialLocations,
                        const std::shared_ptr<spdlog::async_logger>& logger) {
    if(configDataVec.empty()) {
        logger->debug("Empty config vector!");
        return;
    }

    if(!depthFrame->transformation.isValid()) {
        throw std::runtime_error("DepthFrame has invalid Image Transformations. Cannot get intrinsic matrix.");
    }

    spatialLocations.resize(configDataVec.size());
    DepthSampler sampler(*depthFrame);
    const auto depthWidth = sampler.width;
    const auto depthHeight = sampler.height;
    for(size_t i = 0; i < configDataVec.size(); i++) {
        const auto& cfg = configDataVec[i];
        const auto& roi = cfg.roi;
        float maxWidthSize = 1;
        float maxHeightSize = 1;
        const SpatialLocationCalculatorAlgorithm calcAlgo = cfg.calculationAlgorithm;
        const int stepSize = sampler.getStepSize(cfg.stepSize, calcAlgo);
        if(!roi.isNormalized()) {
            maxWidthSize = depthFrame->getWidth();
            maxHeightSize = depthFrame->getHeight();
        }
        if((roi.x + roi.width > maxWidthSize) || (roi.y + roi.height > maxHeightSize)) {
            logger->error("ROI x:{} y:{} width:{} height:{} is not a valid rectangle. Out of depth map range: {}x{}",
                          roi.x,
                          roi.y,
                          roi.width,
                          roi.height,
                          maxWidthSize,
                          maxHeightSize);
            spatialLocations[i] = SpatialLocations();
            continue;
        }

        dai::Rect denormRoi = roi.denormalize(depthWidth, depthHeight);
        const auto bottomRight = denormRoi.bottomRight();
        const auto bounds = clampRectCorners({denormRoi.x, denormRoi.y, bottomRight.x, bottomRight.y}, depthWidth, depthHeight);
        auto& depthStats = sampler.sample(bounds, stepSize, cfg.depthThresholds, DepthSampler::Output::SUMMARY, [](int, int) { return true; });

        SpatialLocations spatialData = {};
        spatialData.depthAverage = depthStats.calculateDepth(SpatialLocationCalculatorAlgorithm::AVERAGE);
        spatialData.depthMin = depthStats.min;
        spatialData.depthMax = depthStats.max;
        spatialData.config = cfg;
        spatialData.depthAveragePixelCount = static_cast<uint32_t>(depthStats.validPixels.size());

        float z = depthStats.calculateDepth(calcAlgo);

        float roiCx = denormRoi.x + denormRoi.width / 2.0f;
        float roiCy = denormRoi.y + denormRoi.height / 2.0f;

        dai::Point3f spatialCoordinates = calculateSpatialCoordinates(z, depthFrame->transformation.getIntrinsicMatrix(), dai::Point2f(roiCx, roiCy));
        logger->trace("Calculated spatial coordinates: {} {} {}", spatialCoordinates.x, spatialCoordinates.y, spatialCoordinates.z);

        spatialData.spatialCoordinates = spatialCoordinates;
        spatialLocations[i] = spatialData;
    }
}

namespace {

struct DetectionDepth {
    DepthSampler sampler;
    const dai::ImgTransformation* depthTransformation;
    const dai::ImgTransformation* detectionsTransformation;
    const SpatialLocationCalculatorConfig* config;
    int step;
    bool aligned;
    bool hasMask;
    span<const uint8_t> remappedMask;
    int maskWidth;
    int maskHeight;

    DetectionDepth(const ImgFrame& depth,
                   const ImgDetections& detections,
                   const ImgTransformation& transform,
                   const SpatialLocationCalculatorConfig& cfg,
                   bool aligned,
                   span<const uint8_t> mask)
        : sampler(depth, aligned ? mask : span<const uint8_t>{}),
          depthTransformation(&depth.transformation),
          detectionsTransformation(&transform),
          config(&cfg),
          step(sampler.getStepSize(cfg.globalStepSize, cfg.globalCalculationAlgorithm)),
          aligned(aligned),
          hasMask(!mask.empty()),
          remappedMask(aligned ? span<const uint8_t>{} : mask),
          maskWidth(static_cast<int>(detections.getSegmentationMaskWidth())),
          maskHeight(static_cast<int>(detections.getSegmentationMaskHeight())) {
        if(mask.empty() && aligned) sampler.cacheIfDense(detections.detections, config->bBoxScaleFactor, step);
        if(!mask.empty()
           && (maskWidth <= 0 || maskHeight <= 0 || mask.size() != static_cast<size_t>(maskWidth) * maskHeight
               || (aligned && (maskWidth != sampler.width || maskHeight != sampler.height)))) {
            throw std::invalid_argument("Invalid segmentation mask dimensions for spatial detection.");
        }
    }

    template <typename Accept = std::nullptr_t>
    float sample(const dai::RotatedRect& rect, int stride, int instance, Accept accept = nullptr) {
        static constexpr bool IS_BOX = std::is_same_v<Accept, std::nullptr_t>;
        const auto bounds = clampRectCorners(rect.getOuterRect(), sampler.width, sampler.height);
        auto validate = [&](int x, int y) {
            if constexpr(!IS_BOX) {
                if(!accept(x, y)) return false;
            }
            if(remappedMask.empty()) return true;
            auto pt = detectionsTransformation->remapPointTo(*depthTransformation, {static_cast<float>(x), static_cast<float>(y)});
            pt = clampPoint(pt, maskWidth - 1, maskHeight - 1);
            return remappedMask[static_cast<size_t>(pt.y) * maskWidth + static_cast<int>(pt.x)] == instance;
        };
        const auto algo = config->globalCalculationAlgorithm;
        const SpatialLocationCalculatorConfigThresholds thresholds{config->globalLowerThreshold, config->globalUpperThreshold};
        auto output = DepthSampler::Output::SUMMARY;
        if(algo == SpatialLocationCalculatorAlgorithm::MEDIAN) {
            output = (IS_BOX && !hasMask) ? DepthSampler::Output::UNMASKED_MEDIAN : DepthSampler::Output::FILTERED_MEDIAN;
        }
        auto& stats = sampler.sample(bounds, stride, thresholds, output, validate, instance);
        return stats.calculateDepth(algo);
    }

    dai::SpatialImgDetection compute(const dai::ImgDetection& detection, int instanceIndex);
};

dai::SpatialImgDetection DetectionDepth::compute(const dai::ImgDetection& detection, int instanceIndex) {
    const int32_t keypointRadius = config->globalKeypointRadius;
    const auto depthWidth = sampler.width;
    const auto depthHeight = sampler.height;
    SpatialLocationCalculatorConfigData boundingBoxMapping;
    boundingBoxMapping.depthThresholds.lowerThreshold = config->globalLowerThreshold;
    boundingBoxMapping.depthThresholds.upperThreshold = config->globalUpperThreshold;
    boundingBoxMapping.calculationAlgorithm = config->globalCalculationAlgorithm;

    const dai::RotatedRect detectionBBox = detection.getBoundingBox();
    dai::RotatedRect denormalizedRect = scaleRect(detectionBBox, config->bBoxScaleFactor);
    // dai::Rect(RotatedRect) rotates normalized values; calculate the outer bounds in pixels of the detections frame.
    const auto detectionsSize = detectionsTransformation->getSize();
    const auto [roiXmin, roiYmin, roiXmax, roiYmax] = denormalizedRect.getOuterRectInFrame(detectionsSize.first, detectionsSize.second);
    boundingBoxMapping.roi = dai::Rect(roiXmin, roiYmin, roiXmax - roiXmin, roiYmax - roiYmin);
    if(!aligned) denormalizedRect = detectionsTransformation->remapRectTo(*depthTransformation, denormalizedRect);
    denormalizedRect = denormalizedRect.denormalize(depthWidth, depthHeight);

    const float z = sample(denormalizedRect, step, instanceIndex);

    dai::Point2f centerPoint = denormalizedRect.center;
    if(!aligned) centerPoint = depthTransformation->remapPointTo(*detectionsTransformation, centerPoint);
    dai::Point3f spatialCoordinates = calculateSpatialCoordinates(z, detectionsTransformation->getIntrinsicMatrix(), centerPoint);

    dai::SpatialImgDetection spatialDetection = createSpatialDetection(detection, spatialCoordinates, *detectionsTransformation);

    if(config->calculateSpatialKeypoints) {  // keypoint depths
        std::vector<dai::SpatialKeypoint> spatialKeypoints;
        const auto keypoints = detection.getKeypoints();
        spatialKeypoints.reserve(keypoints.size());
        for(const auto& kp : keypoints) {
            dai::Point2f mappedKp = dai::Point2f{kp.imageCoordinates.x, kp.imageCoordinates.y};

            const float kpx = mappedKp.x * static_cast<float>(depthWidth);
            const float kpy = mappedKp.y * static_cast<float>(depthHeight);
            dai::RotatedRect keypointRect{
                dai::Point2f{kpx, kpy, false},
                dai::Size2f{static_cast<float>(keypointRadius * 2), static_cast<float>(keypointRadius * 2), false},
                0.0f,
            };

            const float kpz = sample(keypointRect, 1, instanceIndex, [=](int x, int y) {
                return std::hypot(kpx - static_cast<float>(x), kpy - static_cast<float>(y)) <= static_cast<float>(keypointRadius);
            });
            dai::Point2f kpCenter{kpx, kpy};
            if(!aligned) kpCenter = depthTransformation->remapPointTo(*detectionsTransformation, kpCenter);
            dai::Point3f spatialCoordinates = calculateSpatialCoordinates(kpz, detectionsTransformation->getIntrinsicMatrix(), kpCenter);

            spatialKeypoints.push_back(createSpatialKeypoint(kp, spatialCoordinates));
        }
        spatialDetection.setKeypoints(spatialKeypoints);
    }

    spatialDetection.boundingBoxMapping = boundingBoxMapping;

    return spatialDetection;
}

}  // namespace

void computeSpatialDetections(const dai::ImgFrame& depthFrame,
                              const SpatialLocationCalculatorConfig& config,
                              const dai::ImgDetections& imgDetections,
                              dai::SpatialImgDetections& spatialDetections,
                              const std::shared_ptr<spdlog::async_logger>& logger) {
    if(!imgDetections.transformation.has_value()) {
        throw std::runtime_error("No transformation set on ImgDetections. Cannot compute spatial coordinates.");
    }

    if(!imgDetections.transformation.value().isValid()) {
        throw std::runtime_error("ImgDetections has invalid Image Transformations. Cannot map segmentation mask to depth frame.");
    }

    if(!depthFrame.transformation.isValid()) {
        throw std::runtime_error("DepthFrame has invalid Image Transformations. Cannot map segmentation mask to depth frame.");
    }

    const auto& detections = imgDetections.detections;
    spatialDetections.detections.resize(detections.size());
    if(detections.empty()) return;

    const bool areAligned = imgDetections.transformation->isAlignedTo(depthFrame.transformation);
    if(!areAligned) {
        logger->warn(
            "DepthFrame and ImgDetections transformations are not aligned and processing may be slowed down due to need for remapping points. Consider "
            "using "
            "Align node beforehand.");
    }

    const auto mask = config.useSegmentation ? imgDetections.getData() : span<const uint8_t>{};
    DetectionDepth frame(depthFrame, imgDetections, *imgDetections.transformation, config, areAligned, mask);
    for(size_t i = 0; i < detections.size(); ++i) {
        spatialDetections.detections[i] = frame.compute(detections[i], static_cast<int>(i));
    }
}

}  // namespace SpatialUtils
}  // namespace utilities
}  // namespace dai
