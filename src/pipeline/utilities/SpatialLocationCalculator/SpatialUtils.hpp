#pragma once
#include <spdlog/async_logger.h>

#include <cmath>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/datatype/SpatialLocationCalculatorConfig.hpp>
#include <depthai/pipeline/datatype/SpatialLocationCalculatorData.hpp>

#include "depthai/pipeline/datatype/SpatialImgDetections.hpp"

namespace dai {
namespace utilities {
namespace SpatialUtils {

void computeSpatialData(const std::shared_ptr<const dai::ImgFrame>& depthFrame,
                        const std::vector<dai::SpatialLocationCalculatorConfigData>& configDataVec,
                        std::vector<dai::SpatialLocations>& spatialLocations,
                        const std::shared_ptr<spdlog::async_logger>& logger);

void computeSpatialDetections(const dai::ImgFrame& depthFrame,
                              const SpatialLocationCalculatorConfig& config,
                              const dai::ImgDetections& imgDetections,
                              dai::SpatialImgDetections& spatialDetections,
                              const std::shared_ptr<spdlog::async_logger>& logger);
}  // namespace SpatialUtils
}  // namespace utilities
}  // namespace dai