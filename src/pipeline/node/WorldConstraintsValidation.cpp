#include "WorldConstraintsValidation.hpp"

#include <fmt/format.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <numeric>

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include "imgproc/Calib.hpp"
    #include "imgproc/Geometry.hpp"
    #include "pipeline/utilities/Alignment/RectifiedBounds.hpp"
#endif

namespace dai {
namespace node {
namespace detail {

bool ConstraintResidual::fits() const {
    constexpr double MAX_RELATIVE_ERROR = 0.15;
    constexpr double MAX_ERROR_METERS = 0.01;
    return measured && std::isfinite(*measured) && std::isfinite(configured) && configured > 0.0
           && std::abs(*measured - configured) <= std::max(MAX_RELATIVE_ERROR * configured, MAX_ERROR_METERS);
}

bool epipolarErrorContradictsConstraints(double currentPx, double newPx) {
    constexpr double MAX_ERROR_PX = 0.5;
    constexpr double MAX_ERROR_GROWTH = 2.0;
    return !std::isfinite(currentPx) || !std::isfinite(newPx) || currentPx < 0.0 || newPx < 0.0
           || (newPx > MAX_ERROR_PX && newPx > MAX_ERROR_GROWTH * currentPx);
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
namespace {
using Point2 = std::array<double, 2>;
using Vec3 = dai::detail::Vec3;
using dai::detail::dot;
using dai::detail::norm;
using dai::detail::normalize;

struct ReconstructionCamera {
    imgproc::Mat3 intrinsics;
    std::vector<double> distortion;
    bool fisheye = false;
    imgproc::Mat3 rotation;  // base to camera
    Vec3 translation{};

    std::vector<Point2> normalized(const std::vector<Point2>& pixels) const {
        std::vector<Point2> points(pixels.size());
        if(pixels.empty()) {
            return points;
        }
        const auto source = imgproc::pointsView(pixels[0].data(), pixels.size());
        const auto target = imgproc::pointsView(points[0].data(), points.size());
        if(fisheye) {
            imgproc::fisheyeUndistortPoints(source, target, intrinsics, {distortion[0], distortion[1], distortion[2], distortion[3]});
        } else {
            imgproc::undistortPoints(source, target, intrinsics, distortion);
        }
        return points;
    }
    Vec3 toCamera(const Vec3& basePoint) const {
        return dai::detail::mul(rotation, basePoint) + translation;
    }
    Vec3 center() const {
        const auto rotated = dai::detail::mul(rotation.transposed(), translation);
        return {-rotated[0], -rotated[1], -rotated[2]};
    }
};

ReconstructionCamera reconstructionCamera(const CalibrationHandler& calibration,
                                          CameraBoardSocket base,
                                          CameraBoardSocket socket,
                                          const ObservationCamera& observed) {
    const auto& intrinsics = observed.intrinsics;
    const auto pose = calibration.getCameraExtrinsics(base, socket, false, LengthUnit::METER);
    const auto& distortion = observed.distortion;
    ReconstructionCamera camera;
    for(int row = 0; row < 3; ++row) {
        for(int col = 0; col < 3; ++col) {
            camera.intrinsics(row, col) = intrinsics.at(row).at(col);
            camera.rotation(row, col) = pose.at(row).at(col);
        }
        camera.translation[row] = pose.at(row).at(3);
    }
    camera.fisheye = observed.distortionModel == CameraModel::Fisheye;
    const size_t count = camera.fisheye ? 4
                                        : (distortion.size() >= 14   ? 14
                                           : distortion.size() >= 12 ? 12
                                           : distortion.size() >= 8  ? 8
                                           : distortion.size() >= 5  ? 5
                                           : distortion.size() >= 4  ? 4
                                                                     : 0);
    camera.distortion.assign(distortion.begin(), distortion.begin() + static_cast<std::ptrdiff_t>(std::min(count, distortion.size())));
    if(camera.fisheye) camera.distortion.resize(4, 0.0);
    return camera;
}

std::optional<Vec3> triangulate(const std::vector<std::pair<const ReconstructionCamera*, Point2>>& views) {  // nullopt: < 2 views or behind a camera
    if(views.size() < 2) {
        return std::nullopt;
    }
    std::vector<double> system(8 * views.size());
    for(size_t idx = 0; idx < views.size(); ++idx) {
        const ReconstructionCamera* camera = views[idx].first;
        const Point2& point = views[idx].second;
        for(int col = 0; col < 4; ++col) {
            const auto entry = [&](int row) { return col < 3 ? camera->rotation(row, col) : camera->translation[row]; };
            system[(2 * idx) * 4 + col] = point[0] * entry(2) - entry(0);
            system[(2 * idx + 1) * 4 + col] = point[1] * entry(2) - entry(1);
        }
    }
    std::array<double, 4> solution{};
    imgproc::svdSolveZ(system, solution);
    const double w = solution[3];
    if(std::abs(w) < 1e-12) {
        return std::nullopt;
    }
    const Vec3 point{solution[0] / w, solution[1] / w, solution[2] / w};
    for(const auto& view : views) {
        if(!(view.first->toCamera(point)[2] > 0.0)) {
            return std::nullopt;
        }
    }
    return point;
}

std::optional<double> median(std::vector<double> values) {
    values.erase(std::remove_if(values.begin(), values.end(), [](double value) { return !std::isfinite(value); }), values.end());
    if(values.empty()) {
        return std::nullopt;
    }
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    if(values.size() % 2 == 0) {
        return (*std::max_element(values.begin(), middle) + *middle) / 2.0;  // nth_element puts the lower half before middle
    }
    return *middle;
}

}  // namespace

std::vector<ConstraintResidual> worldConstraintResiduals(const WorldConstraints& constraints,
                                                         const std::deque<MarkerObservationSet>& observationSets,
                                                         const CalibrationHandler& calibration,
                                                         CameraBoardSocket base,
                                                         const std::map<CameraBoardSocket, ObservationCamera>& cameras) {
    std::map<CameraBoardSocket, ReconstructionCamera> converted;
    for(const auto& [socket, observed] : cameras) {
        converted.emplace(socket, reconstructionCamera(calibration, base, socket, observed));
    }
    for(const auto& distance : constraints.socketDistances) {  // Referenced sockets without images still need their camera center
        if(converted.count(distance.socket) == 0) {
            converted.emplace(distance.socket,
                              reconstructionCamera(calibration,
                                                   base,
                                                   distance.socket,
                                                   {calibration.getCameraIntrinsics(distance.socket),
                                                    calibration.getDistortionCoefficients(distance.socket),
                                                    calibration.getDistortionModel(distance.socket)}));
        }
    }
    const auto toPixels = [](const std::vector<std::array<float, 2>>& points) {
        std::vector<Point2> pixels;
        pixels.reserve(points.size());
        for(const auto& point : points) {
            pixels.push_back({point[0], point[1]});
        }
        return pixels;
    };

    std::vector<std::vector<double>> markerDistances(constraints.markerDistances.size());
    std::vector<std::vector<double>> socketDistances(constraints.socketDistances.size());
    std::vector<std::vector<double>> markerSizes(constraints.markerSizes.size());
    for(const auto& set : observationSets) {
        std::map<int32_t, Vec3> points;
        for(const auto& [markerId, centers] : set.centers) {
            std::vector<std::pair<const ReconstructionCamera*, Point2>> views;
            for(const auto& [socket, center] : centers) {
                const auto camera = converted.find(socket);
                if(camera != converted.end()) {
                    views.emplace_back(&camera->second, camera->second.normalized({Point2{center[0], center[1]}}).front());
                }
            }
            if(const auto point = triangulate(views)) {
                points.emplace(markerId, *point);
            }
        }
        for(size_t idx = 0; idx < constraints.markerDistances.size(); ++idx) {
            const auto a = points.find(constraints.markerDistances[idx].markerA);
            const auto b = points.find(constraints.markerDistances[idx].markerB);
            if(a != points.end() && b != points.end()) {
                markerDistances[idx].push_back(norm(a->second - b->second));
            }
        }
        for(size_t idx = 0; idx < constraints.socketDistances.size(); ++idx) {
            const auto point = points.find(constraints.socketDistances[idx].marker);
            const auto camera = converted.find(constraints.socketDistances[idx].socket);
            if(point != points.end() && camera != converted.end()) {
                socketDistances[idx].push_back(norm(point->second - camera->second.center()));
            }
        }
        for(size_t idx = 0; idx < constraints.markerSizes.size(); ++idx) {
            const auto markerId = constraints.markerSizes[idx].marker;
            const auto outlines = set.outlines.find(markerId);
            const auto point = points.find(markerId);
            if(outlines == set.outlines.end() || point == points.end()) {
                continue;
            }
            if(constraints.markerType == MarkerType::ARUCO) {
                std::vector<Vec3> corners;
                for(size_t corner = 0; corner < 4; ++corner) {
                    std::vector<std::pair<const ReconstructionCamera*, Point2>> views;
                    for(const auto& [socket, outline] : outlines->second) {
                        const auto camera = converted.find(socket);
                        if(camera != converted.end() && outline.corners.size() == 4) {
                            views.emplace_back(&camera->second, camera->second.normalized(toPixels({outline.corners[corner]})).front());
                        }
                    }
                    if(const auto position = triangulate(views)) {
                        corners.push_back(*position);
                    }
                }
                if(corners.size() == 4) {
                    double perimeter = 0.0;
                    for(size_t corner = 0; corner < 4; ++corner) {
                        perimeter += norm(corners[corner] - corners[(corner + 1) % 4]);
                    }
                    markerSizes[idx].push_back(perimeter / 4.0);
                }
            } else {
                std::vector<double> diameters;  // Largest angular radius of a circle is not foreshortened: gives the diameter
                const auto centers = set.centers.find(markerId);
                for(const auto& [socket, outline] : outlines->second) {
                    const auto camera = converted.find(socket);
                    if(camera == converted.end() || outline.outerEdge.empty() || centers == set.centers.end() || centers->second.count(socket) == 0) {
                        continue;
                    }
                    const auto& centerPx = centers->second.at(socket);
                    const auto centerPoint = camera->second.normalized({Point2{centerPx[0], centerPx[1]}}).front();
                    const auto centerRay = normalize({centerPoint[0], centerPoint[1], 1.0});
                    double largestAngle = 0.0;
                    for(const auto& edge : camera->second.normalized(toPixels(outline.outerEdge))) {
                        const auto ray = normalize({edge[0], edge[1], 1.0});
                        largestAngle = std::max(largestAngle, std::acos(std::clamp(dot(ray, centerRay), -1.0, 1.0)));
                    }
                    diameters.push_back(2.0 * norm(camera->second.toCamera(point->second)) * std::tan(largestAngle));
                }
                if(!diameters.empty()) {
                    markerSizes[idx].push_back(std::accumulate(diameters.begin(), diameters.end(), 0.0) / static_cast<double>(diameters.size()));
                }
            }
        }
    }

    std::vector<ConstraintResidual> residuals;
    for(size_t idx = 0; idx < constraints.markerDistances.size(); ++idx) {
        const auto& distance = constraints.markerDistances[idx];
        residuals.push_back(
            {fmt::format("the distance between markers {} and {}", distance.markerA, distance.markerB), distance.distance, median(markerDistances[idx])});
    }
    for(size_t idx = 0; idx < constraints.socketDistances.size(); ++idx) {
        const auto& distance = constraints.socketDistances[idx];
        residuals.push_back({fmt::format("the distance between marker {} and {}", distance.marker, toString(distance.socket)),
                             distance.distance,
                             median(socketDistances[idx])});
    }
    for(size_t idx = 0; idx < constraints.markerSizes.size(); ++idx) {
        residuals.push_back(
            {fmt::format("the size of marker {}", constraints.markerSizes[idx].marker), constraints.markerSizes[idx].size, median(markerSizes[idx])});
    }
    return residuals;
}
#endif

}  // namespace detail
}  // namespace node
}  // namespace dai
