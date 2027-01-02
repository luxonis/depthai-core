#pragma once

#include <depthai/common/WorldConstraints.hpp>
#include <depthai/device/CalibrationHandler.hpp>
#include <deque>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace dai {
namespace node {
namespace detail {

struct ObservationCamera {
    std::vector<std::vector<float>> intrinsics;
    std::vector<float> distortion;
    CameraModel distortionModel = CameraModel::Perspective;
};

struct ConstraintResidual {
    std::string what;
    double configured = 0.0;
    std::optional<double> measured;
    bool fits() const;
};

bool epipolarErrorContradictsConstraints(double currentPx, double newPx);

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
std::vector<ConstraintResidual> worldConstraintResiduals(const WorldConstraints& constraints,
                                                         const std::deque<MarkerObservationSet>& observationSets,
                                                         const CalibrationHandler& calibration,
                                                         CameraBoardSocket base,
                                                         const std::map<CameraBoardSocket, ObservationCamera>& cameras);
#endif

}  // namespace detail
}  // namespace node
}  // namespace dai
