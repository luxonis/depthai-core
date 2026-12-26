#include "depthai/pipeline/node/DynamicCalibrationNode.hpp"

#include "utility/ErrorMacros.hpp"
#include "utility/ImgFrameView.hpp"
#include "utility/Logging.hpp"

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    #include <opencv2/opencv.hpp>
#endif
#include <fmt/ranges.h>
#ifdef __GLIBC__
    #include <malloc.h>
#endif

#include <ThreadControl.hpp>
#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <pipeline/ThreadedNodeImpl.hpp>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <utility/ErrorMacros.hpp>
#include <vector>

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/depthai.hpp"
#include "depthai/pipeline/datatype/DynamicCalibrationControl.hpp"
#include "depthai/pipeline/datatype/DynamicCalibrationResults.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/utility/CompilerWarnings.hpp"
#include "depthai/utility/matrixOps.hpp"
#include "depthai/utility/spimpl.h"
#include "pipeline/node/DynamicCalibrationTransforms.hpp"
#include "pipeline/node/DynamicCalibrationUtils.hpp"
#include "pipeline/node/WorldConstraintsValidation.hpp"
#include "utility/Telemetry.hpp"

namespace dai {
namespace node {

namespace {

bool isExpectedCalibrationInfoMessage(const std::string& message) {
    return message == "Not enough coverage" || message == "Not enough data" || message == "No data"
           || message == "Requested sensors are not connected by measurement pairs"
           || message == "A multisensor pairwise recalibration changed the translation direction by 15 degrees or more";
}

struct DynamicCalibrationTelemetryAggregateState {
    std::mutex mutex;
    std::string telemetryDeviceId;
    std::uint64_t totalCommands = 0;
    std::uint64_t calibrateCommands = 0;
    std::uint64_t calibrationQualityCommands = 0;
    std::uint64_t startCalibrationCommands = 0;
    std::uint64_t loadImageCommands = 0;
    std::uint64_t applyCalibrationCommands = 0;
    std::uint64_t stopCalibrationCommands = 0;
    std::uint64_t resetDataCommands = 0;
    std::uint64_t setPerformanceModeCommands = 0;
    std::uint64_t computeCalibrationMetricsCommands = 0;
    std::uint64_t calibrationResultCallbacks = 0;
    std::uint64_t metricsResultCallbacks = 0;
    std::uint64_t qualityResultCallbacks = 0;
    std::uint64_t applyResultCallbacks = 0;
    std::uint64_t successfulCalibrations = 0;
    std::uint64_t failedCalibrations = 0;
    double sampsonErrorCurrentSum = 0.0;
    double sampsonErrorNewSum = 0.0;
    std::uint64_t sampsonErrorSamples = 0;
    std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::array<double, 3>> pairwiseRotationDifferenceSums;
    std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::uint64_t> pairwiseRotationDifferenceSamples;
};

void addPairwiseRotationDifferenceAverages(
    nlohmann::json& properties,
    const std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::array<double, 3>>& pairwiseRotationDifferenceSums,
    const std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::uint64_t>& pairwiseRotationDifferenceSamples) {
    auto pairwiseProperties = nlohmann::json::array();
    for(const auto& [socketPair, rotationSum] : pairwiseRotationDifferenceSums) {
        const auto sampleCountIt = pairwiseRotationDifferenceSamples.find(socketPair);
        const auto sampleCount = sampleCountIt == pairwiseRotationDifferenceSamples.end() ? std::uint64_t{0} : sampleCountIt->second;
        if(sampleCount == 0) {
            continue;
        }

        const auto socketA = dai::toString(socketPair.first);
        const auto socketB = dai::toString(socketPair.second);
        pairwiseProperties.push_back({{"socket_a", socketA},
                                      {"socket_b", socketB},
                                      {"rotation_difference_avg_deg",
                                       {rotationSum[0] / static_cast<double>(sampleCount),
                                        rotationSum[1] / static_cast<double>(sampleCount),
                                        rotationSum[2] / static_cast<double>(sampleCount)}},
                                      {"samples", sampleCount}});
    }

    properties["dynamic_calibration_pairwise_rotation_difference"] = std::move(pairwiseProperties);
}

void addDynamicCalibrationTelemetryProperties(nlohmann::json& properties, const DynamicCalibrationTelemetryAggregateState& state) {
    properties["telemetry_device_id"] = state.telemetryDeviceId;
    properties["dynamic_calibration_total_commands"] = properties.value("dynamic_calibration_total_commands", std::uint64_t{0}) + state.totalCommands;

    auto& commandCounts = properties["dynamic_calibration_command_counts"];
    if(!commandCounts.is_object()) {
        commandCounts = nlohmann::json::object();
    }
    commandCounts["calibrate"] = commandCounts.value("calibrate", std::uint64_t{0}) + state.calibrateCommands;
    commandCounts["calibration_quality"] = commandCounts.value("calibration_quality", std::uint64_t{0}) + state.calibrationQualityCommands;
    commandCounts["start_calibration"] = commandCounts.value("start_calibration", std::uint64_t{0}) + state.startCalibrationCommands;
    commandCounts["load_image"] = commandCounts.value("load_image", std::uint64_t{0}) + state.loadImageCommands;
    commandCounts["apply_calibration"] = commandCounts.value("apply_calibration", std::uint64_t{0}) + state.applyCalibrationCommands;
    commandCounts["stop_calibration"] = commandCounts.value("stop_calibration", std::uint64_t{0}) + state.stopCalibrationCommands;
    commandCounts["reset_data"] = commandCounts.value("reset_data", std::uint64_t{0}) + state.resetDataCommands;
    commandCounts["set_performance_mode"] = commandCounts.value("set_performance_mode", std::uint64_t{0}) + state.setPerformanceModeCommands;
    commandCounts["compute_calibration_metrics"] =
        commandCounts.value("compute_calibration_metrics", std::uint64_t{0}) + state.computeCalibrationMetricsCommands;

    auto& callbackCounts = properties["dynamic_calibration_callback_counts"];
    if(!callbackCounts.is_object()) {
        callbackCounts = nlohmann::json::object();
    }
    callbackCounts["calibration_result"] = callbackCounts.value("calibration_result", std::uint64_t{0}) + state.calibrationResultCallbacks;
    callbackCounts["metrics_result"] = callbackCounts.value("metrics_result", std::uint64_t{0}) + state.metricsResultCallbacks;
    callbackCounts["quality_result"] = callbackCounts.value("quality_result", std::uint64_t{0}) + state.qualityResultCallbacks;
    callbackCounts["apply_result"] = callbackCounts.value("apply_result", std::uint64_t{0}) + state.applyResultCallbacks;

    properties["dynamic_calibration_successful_calibrations"] =
        properties.value("dynamic_calibration_successful_calibrations", std::uint64_t{0}) + state.successfulCalibrations;
    properties["dynamic_calibration_failed_calibrations"] =
        properties.value("dynamic_calibration_failed_calibrations", std::uint64_t{0}) + state.failedCalibrations;
    properties["dynamic_calibration_sampson_error_samples"] =
        properties.value("dynamic_calibration_sampson_error_samples", std::uint64_t{0}) + state.sampsonErrorSamples;
    properties["dynamic_calibration_sampson_error_current_sum"] =
        properties.value("dynamic_calibration_sampson_error_current_sum", 0.0) + state.sampsonErrorCurrentSum;
    properties["dynamic_calibration_sampson_error_new_sum"] = properties.value("dynamic_calibration_sampson_error_new_sum", 0.0) + state.sampsonErrorNewSum;

    const auto sampsonErrorSamples = properties.value("dynamic_calibration_sampson_error_samples", std::uint64_t{0});
    const auto sampsonErrorCurrentSum = properties.value("dynamic_calibration_sampson_error_current_sum", 0.0);
    const auto sampsonErrorNewSum = properties.value("dynamic_calibration_sampson_error_new_sum", 0.0);
    properties["dynamic_calibration_avg_sampson_error_current"] =
        sampsonErrorSamples == 0 ? 0.0 : sampsonErrorCurrentSum / static_cast<double>(sampsonErrorSamples);
    properties["dynamic_calibration_avg_sampson_error_new"] = sampsonErrorSamples == 0 ? 0.0 : sampsonErrorNewSum / static_cast<double>(sampsonErrorSamples);

    addPairwiseRotationDifferenceAverages(properties, state.pairwiseRotationDifferenceSums, state.pairwiseRotationDifferenceSamples);
}

void addDynamicCalibrationResultTelemetry(DynamicCalibrationTelemetryAggregateState& state, const CalibrationQuality::Data& qualityData) {
    std::lock_guard<std::mutex> lock(state.mutex);
    state.successfulCalibrations += 1;
    state.sampsonErrorCurrentSum += static_cast<double>(qualityData.sampsonErrorCurrent);
    state.sampsonErrorNewSum += static_cast<double>(qualityData.sampsonErrorNew);
    state.sampsonErrorSamples += 1;
    for(const auto& [socketPair, rotationChange] : qualityData.pairwiseRotationDifference) {
        auto& rotationSum = state.pairwiseRotationDifferenceSums[socketPair];
        const auto copyCount = std::min<std::size_t>(3, rotationChange.size());
        for(std::size_t axis = 0; axis < copyCount; ++axis) {
            rotationSum[axis] += static_cast<double>(rotationChange[axis]);
        }
        state.pairwiseRotationDifferenceSamples[socketPair] += 1;
    }
}

bool isModularCameraBoard(const std::string& productName, const std::string& boardName) {  // User-mounted cameras: DCL must not force a perpendicular baseline
    const auto containsFfc = [](std::string name) {
        std::transform(name.begin(), name.end(), name.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
        return name.find("FFC") != std::string::npos;
    };
    return containsFfc(productName) || containsFfc(boardName);
}

std::string joinIds(const std::vector<int32_t>& ids) {
    if(ids.empty()) {
        return "none";
    }
    std::string joined;
    for(const auto id : ids) {
        joined += (joined.empty() ? "" : ", ") + std::to_string(id);
    }
    return joined;
}

void applyThreadPolicy(const DynamicCalibrationThreadPolicy& policy, spdlog::logger& logger) {
    if(!policy.schedulerThreads && !policy.openCvThreads && !policy.niceness && !policy.cpuAffinity) {
        return;
    }
    const auto maxThreads = static_cast<int32_t>(std::max(1U, std::thread::hardware_concurrency()));
    auto takeCount = [&](const std::optional<int32_t>& value, const char* name) -> std::optional<size_t> {
        if(!value) return std::nullopt;
        if(*value < 1 || *value > maxThreads) {
            logger.error("DynamicCalibration thread policy: {} must be 1 to {}, got {}; ignoring it", name, maxThreads, *value);
            return std::nullopt;
        }
        return static_cast<size_t>(*value);
    };
    dcl::ThreadPolicy dclPolicy;
    dclPolicy.schedulerThreads = takeCount(policy.schedulerThreads, "schedulerThreads");
    dclPolicy.openCvThreads = takeCount(policy.openCvThreads, "openCvThreads");
    dclPolicy.niceness = policy.niceness;
    if(policy.cpuAffinity) {
        dclPolicy.cpuAffinity = std::vector<unsigned int>(policy.cpuAffinity->begin(), policy.cpuAffinity->end());
    }
    const dcl::Result<void> result = dcl::setThreadPolicy(dclPolicy);
    if(result.errorCode != 0) {
        logger.log(result.passed() ? spdlog::level::warn : spdlog::level::err, "DynamicCalibration thread policy: {}", result.errorMessage());
    }
    const dcl::ThreadPolicy applied = dcl::getThreadPolicy();
    const std::string cpus = !applied.cpuAffinity           ? "inherited"
                             : applied.cpuAffinity->empty() ? "all"
                                                            : fmt::format("{}", fmt::join(*applied.cpuAffinity, ","));
    logger.info("DynamicCalibration thread policy in effect: {} scheduler threads, {} OpenCV threads, nice {}, cpus {}",
                applied.schedulerThreads.value_or(0),
                applied.openCvThreads.value_or(0),
                applied.niceness ? std::to_string(*applied.niceness) : std::string("inherited"),
                cpus);
}

}  // namespace

std::vector<std::vector<float>> DclUtils::calibrationHandleToTransform(const std::shared_ptr<const dcl::CameraCalibrationHandle>& calibration) {
    dcl::scalar_t rvec[3];
    calibration->getRvec(rvec);
    const double rvecDouble[3] = {static_cast<double>(rvec[0]), static_cast<double>(rvec[1]), static_cast<double>(rvec[2])};

    dcl::scalar_t tvec[3];
    calibration->getTvec(tvec);
    return matrix::toVecMatrix4x4(matrix::createTransformationMatrix(
        matrix::rvecToRotationMatrix(rvecDouble), dai::Point3f{static_cast<float>(tvec[0]), static_cast<float>(tvec[1]), static_cast<float>(tvec[2])}));
}

std::vector<std::vector<float>> DclUtils::calibrationHandleToCameraMatrix(const std::shared_ptr<const dcl::CameraCalibrationHandle>& calibration) {
    dcl::scalar_t matrix[9];
    calibration->getCameraMatrix(matrix);
    return {{static_cast<float>(matrix[0]), static_cast<float>(matrix[1]), static_cast<float>(matrix[2])},
            {static_cast<float>(matrix[3]), static_cast<float>(matrix[4]), static_cast<float>(matrix[5])},
            {static_cast<float>(matrix[6]), static_cast<float>(matrix[7]), static_cast<float>(matrix[8])}};
}

std::vector<CameraBoardSocket> DclUtils::buildSocketConnection(const EepromData& eepromData) {
    std::vector<CameraBoardSocket> referencedSockets;
    referencedSockets.reserve(eepromData.cameraData.size());
    for(const auto& [socket, info] : eepromData.cameraData) {
        (void)socket;
        if(info.extrinsics.toCameraSocket != CameraBoardSocket::AUTO) {
            referencedSockets.push_back(info.extrinsics.toCameraSocket);
        }
    }

    std::vector<CameraBoardSocket> headCandidates;
    headCandidates.reserve(eepromData.cameraData.size());
    for(const auto& [socket, info] : eepromData.cameraData) {
        (void)info;
        if(std::find(referencedSockets.begin(), referencedSockets.end(), socket) == referencedSockets.end()) {
            headCandidates.push_back(socket);
        }
    }

    if(headCandidates.size() != 1) {
        throw std::runtime_error("Calibration must contain a single socketConnection head.");
    }

    std::vector<CameraBoardSocket> connection;
    connection.reserve(eepromData.cameraData.size());

    auto currentSocket = headCandidates.front();
    while(currentSocket != CameraBoardSocket::AUTO) {
        if(std::find(connection.begin(), connection.end(), currentSocket) != connection.end()) {
            throw std::runtime_error("Cyclic socketConnection detected in calibration.");
        }

        const auto currentIt = eepromData.cameraData.find(currentSocket);
        if(currentIt == eepromData.cameraData.end()) {
            throw std::runtime_error("socketConnection references a socket missing from calibration.");
        }

        connection.push_back(currentSocket);
        currentSocket = currentIt->second.extrinsics.toCameraSocket;
    }

    if(connection.size() != eepromData.cameraData.size()) {
        throw std::runtime_error("Calibration socketConnection does not cover all calibrated sockets.");
    }

    return connection;
}

std::vector<std::vector<float>> DclUtils::computeBaseToSocketTransform(const CalibrationHandler& currentCalibration,
                                                                       const std::variant<CameraBoardSocket, HousingCoordinateSystem>& boardSocketBase,
                                                                       CameraBoardSocket boardSocket) {
    if(const auto* cameraBase = std::get_if<CameraBoardSocket>(&boardSocketBase)) {
        if(*cameraBase == boardSocket) {
            return {{1.0f, 0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 0.0f, 1.0f}};
        }
        return currentCalibration.getCameraExtrinsics(*cameraBase, boardSocket, false, LengthUnit::METER);
    }

    auto socketToHousingTransform = currentCalibration.getHousingCalibration(boardSocket, HousingCoordinateSystem::AUTO, false, LengthUnit::METER);
    matrix::invertSe3Matrix4x4InPlace(socketToHousingTransform);
    return socketToHousingTransform;
}

class DynamicCalibration::Impl {
   public:
    std::shared_ptr<dcl::Device> device;
    dcl::DynamicCalibration dynCalibImpl;
    std::optional<CalibrationHandler> factoryCalibration;
    bool perpendicularOpticalAxis = true;
    std::shared_ptr<DynamicCalibrationTelemetryAggregateState> telemetryAggregateState = std::make_shared<DynamicCalibrationTelemetryAggregateState>();
    utility::Telemetry::AggregateMetricsHandle telemetryAggregateMetricsHandle = 0;
};

DynamicCalibration::CalibrationFlashError::~CalibrationFlashError() = default;

DynamicCalibration::~DynamicCalibration() {
    if(pimplDCL && pimplDCL->telemetryAggregateMetricsHandle != 0) {
        utility::Telemetry::getInstance().removeAggregateMetrics(pimplDCL->telemetryAggregateMetricsHandle);
        pimplDCL->telemetryAggregateMetricsHandle = 0;
    }
}

DynamicCalibration::Properties& DynamicCalibration::getProperties() {
    return properties;
}

void DynamicCalibration::setWorldConstraints(const WorldConstraints& constraints) {
    DAI_CHECK_V(!getParentPipeline().isBuilt(), "DynamicCalibration::setWorldConstraints: cannot change the world constraints once the pipeline is built");
    constraints.validate();
    if(constraints.empty()) {
        throw std::invalid_argument("DynamicCalibration::setWorldConstraints: at least one marker distance, socket distance or marker size is required");
    }
    properties.worldConstraints = constraints;
}

void DynamicCalibration::setWorldConstraintsFromJson(const std::string& json) {
    setWorldConstraints(WorldConstraints::fromJsonString(json));
}

void DynamicCalibration::setWorldConstraintsFromFile(const std::filesystem::path& path) {
    setWorldConstraints(WorldConstraints::fromFile(path));
}

void DynamicCalibration::clearWorldConstraints() {
    DAI_CHECK_V(!getParentPipeline().isBuilt(), "DynamicCalibration::clearWorldConstraints: cannot change the world constraints once the pipeline is built");
    properties.worldConstraints.reset();
}

std::optional<WorldConstraints> DynamicCalibration::getWorldConstraints() const {
    return properties.worldConstraints;
}

void DynamicCalibration::warnMetricReferenceMissing(const std::string& reason) {
    if(!metricReferenceWarningIssued) {
        logger->warn("Marker constraints are configured but cannot be applied yet ({}), calibrating without a metric reference", reason);
        metricReferenceWarningIssued = true;
    } else {
        logger->debug("Marker constraints not applied: {}", reason);
    }
}

void DynamicCalibration::warnConstraintMismatch(const std::string& reason) {
    if(!constraintMismatchWarningIssued) {
        logger->warn("Calibration rejected: {}", reason);
        constraintMismatchWarningIssued = true;
    } else {
        logger->debug("Calibration rejected: {}", reason);
    }
}

void DynamicCalibration::setThreadPolicy(const DynamicCalibrationThreadPolicy& policy) {
    DAI_CHECK_V(!getParentPipeline().isBuilt(), "DynamicCalibration::setThreadPolicy: cannot change the thread policy once the pipeline is built");
    properties.threadPolicy = policy;
}

DynamicCalibrationThreadPolicy DynamicCalibration::getThreadPolicy() const {
    return properties.threadPolicy;
}

void DynamicCalibration::trackMissingMarkers(bool accepted) {
    constexpr std::chrono::seconds kMarkersMissingWarnAfter{5};
    constexpr std::chrono::seconds kMarkersMissingWarnPeriod{30};
    const auto now = std::chrono::steady_clock::now();
    if(accepted) {
        if(markersMissingReportedAt) {
            logger->info("Every configured marker is seen by two cameras again");
        }
        markersMissingSince.reset();
        markersMissingReportedAt.reset();
        return;
    }
    if(!markersMissingSince) {
        markersMissingSince = now;
    }
    const bool due =
        markersMissingReportedAt ? now - *markersMissingReportedAt >= kMarkersMissingWarnPeriod : now - *markersMissingSince >= kMarkersMissingWarnAfter;
    if(!due || !lastMarkerCoverage) {
        return;
    }
    markersMissingReportedAt = now;
    std::string tooSmall;
    for(const auto& [id, sizePx] : lastMarkerCoverage->tooSmallPx) {
        tooSmall += fmt::format("{}{} ({:.1f} px)", tooSmall.empty() ? "" : ", ", id, sizePx);
    }
    const bool noneSeen = lastMarkerCoverage->seenBy.empty() && lastMarkerCoverage->tooSmallPx.empty();
    logger->warn("No image set loaded for {} s, markers not seen by two cameras: {}{}. Calibration waits until every configured marker is visible{}",
                 std::chrono::duration_cast<std::chrono::seconds>(now - *markersMissingSince).count(),
                 joinIds(lastMarkerCoverage->missingMarkers),
                 tooSmall.empty() ? "" : fmt::format(", too small (minimum {:.0f} px): {}", DclUtils::kMinMarkerSizePx, tooSmall),
                 noneSeen ? fmt::format("; none of them has been detected, check markerType{} and the marker ids",
                                        properties.worldConstraints && properties.worldConstraints->markerType == MarkerType::ARUCO ? " / arucoDictionary" : "")
                          : "");
}

const DynamicCalibration::ConnectedSensor* DynamicCalibration::findConnectedSensor(CameraBoardSocket socket) const {
    const auto it = std::find_if(connectedSensors.begin(), connectedSensors.end(), [socket](const ConnectedSensor& sensor) { return sensor.socket == socket; });
    return it != connectedSensors.end() ? &(*it) : nullptr;
}

void DynamicCalibration::setRunOnHost(bool runOnHost) {
    DAI_CHECK_V(runOnHost || !device || device->getPlatform() == Platform::RVC4, "DynamicCalibration: running on device is supported only on RVC4");
    runOnHostVar = runOnHost;
    sync->setRunOnHost(runOnHost);  // Sync follows the node, otherwise every frame would still cross the link
}
bool DynamicCalibration::runOnHost() const {
    return runOnHostVar;
}

CalibrationHandler DynamicCalibration::readFactoryCalibration() {
    return device->readFactoryCalibration();
}

std::vector<StereoPair> DynamicCalibration::getStereoPairs() {
    return device->getStereoPairs();
}

std::pair<std::string, std::string> DynamicCalibration::getProductAndBoardName() {
    return {device->getProductName(), device->readCalibrationOrDefault().getEepromData().boardName};
}

Platform DynamicCalibration::getPlatform() const {
    return device ? device->getPlatform() : Platform::RVC4;  // No device handle inside the RVC4 firmware
}

void DynamicCalibration::applyCalibration(const CalibrationHandler& handler, bool flash) {
    device->setCalibration(handler);
    if(flash) {
        try {
            device->flashCalibration(handler);
        } catch(const std::exception& ex) {
            throw CalibrationFlashError(ex.what());
        }
    }
}

void DynamicCalibration::ensureInitialized() {
    logger = pimpl->logger;
    if(pimplDCL) {
        return;
    }
    pimplDCL = spimpl::make_impl<Impl>();
    auto telemetryState = pimplDCL->telemetryAggregateState;
    pimplDCL->telemetryAggregateMetricsHandle = utility::Telemetry::getInstance().addAggregateMetrics([telemetryState](nlohmann::json& properties) {
        std::lock_guard<std::mutex> stateLock(telemetryState->mutex);
        if(telemetryState->telemetryDeviceId.empty()) {
            return;
        }

        auto& byDevice = properties["dynamic_calibration_by_device"];
        if(!byDevice.is_object()) {
            byDevice = nlohmann::json::object();
        }

        auto& deviceProperties = byDevice[telemetryState->telemetryDeviceId];
        if(!deviceProperties.is_object()) {
            deviceProperties = nlohmann::json::object();
        }

        addDynamicCalibrationTelemetryProperties(deviceProperties, *telemetryState);
    });
}

void DynamicCalibration::buildInternal() {
    ensureInitialized();
    sync->out.link(syncInput);
    sync->setRunOnHost(true);
}

void DynamicCalibration::postBuildStage() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4  // Checked again here: setRunOnHost() cannot check a node without a device
    DAI_CHECK_V(runOnHostVar || (device && device->getPlatform() == Platform::RVC4), "DynamicCalibration: running on device requires an RVC4 device");
    auto eraseIfUnused = [&](const std::string& name) {
        auto it = inputs.find({inputs.name, name});
        if(it != inputs.end() && !it->second.isConnected() && inputs.size() > 1) {
            logger->trace("Ignoring unconnected DynamicCalibration input '{}'", name);
            inputs.erase(it);
        }
    };

    eraseIfUnused(leftInputName);
    eraseIfUnused(rightInputName);
    eraseIfUnused(rgbInputName);
#endif
}

std::shared_ptr<dcl::CameraCalibrationHandle> DclUtils::convertDaiCalibrationToDcl(const CalibrationHandler& currentCalibration,
                                                                                   std::variant<CameraBoardSocket, HousingCoordinateSystem> boardSocketBase,
                                                                                   CameraBoardSocket boardSocket,
                                                                                   const std::vector<std::vector<float>>& intrinsicsOverride,
                                                                                   const std::vector<float>& distortionOverride,
                                                                                   const CameraModel distortionModelOverride) {
    const auto baseToSocketTransform = DclUtils::computeBaseToSocketTransform(currentCalibration, boardSocketBase, boardSocket);

    return DclUtils::createDclCalibration(matrix::vectorMatrixToMatrix3x3(intrinsicsOverride),
                                          distortionOverride,
                                          matrix::extractRotationMatrix(baseToSocketTransform),
                                          matrix::extractTranslationVector(baseToSocketTransform),
                                          distortionModelOverride);
}

void DclUtils::setHousingToDai(CalibrationHandler& calibHandler, const std::vector<std::vector<float>>& transformHousingToHousingOrigin) {
    auto translationHousingToHousingOrigin = matrix::extractTranslationVector(transformHousingToHousingOrigin);
    calibHandler.setHousingToHousingOriginExtrinsics(
        matrix::extractRotationMatrix(transformHousingToHousingOrigin), translationHousingToHousingOrigin, LengthUnit::METER);
}

dcl::PerformanceMode DclUtils::daiPerformanceModeToDclPerformanceMode(const dai::DynamicCalibrationControl::PerformanceMode mode) {
    switch(mode) {
        case DynamicCalibrationControl::PerformanceMode::DEFAULT:
            return dcl::PerformanceMode::DEFAULT;
        case DynamicCalibrationControl::PerformanceMode::STATIC_SCENERY:
            return dcl::PerformanceMode::STATIC_SCENERY;
        case DynamicCalibrationControl::PerformanceMode::OPTIMIZE_SPEED:
            return dcl::PerformanceMode::OPTIMIZE_SPEED;
        case DynamicCalibrationControl::PerformanceMode::OPTIMIZE_PERFORMANCE:
            return dcl::PerformanceMode::OPTIMIZE_PERFORMANCE;
        case DynamicCalibrationControl::PerformanceMode::SKIP_CHECKS:
            return dcl::PerformanceMode::SKIP_CHECKS;
        case DynamicCalibrationControl::PerformanceMode::RELAXED_COVERAGE:
            return dcl::PerformanceMode::RELAXED_COVERAGE;
        default:
            throw std::invalid_argument("Unknown PerformanceMode");
    }
}

dcl::ArucoDictionary DclUtils::toDclArucoDictionary(ArucoDictionary dictionary) {
    switch(dictionary) {
        case ArucoDictionary::DICT_4X4_50:
            return dcl::ArucoDictionary::DICT_4X4_50;
        case ArucoDictionary::DICT_4X4_100:
            return dcl::ArucoDictionary::DICT_4X4_100;
        case ArucoDictionary::DICT_4X4_250:
            return dcl::ArucoDictionary::DICT_4X4_250;
        case ArucoDictionary::DICT_4X4_1000:
            return dcl::ArucoDictionary::DICT_4X4_1000;
        case ArucoDictionary::DICT_5X5_50:
            return dcl::ArucoDictionary::DICT_5X5_50;
        case ArucoDictionary::DICT_5X5_100:
            return dcl::ArucoDictionary::DICT_5X5_100;
        case ArucoDictionary::DICT_5X5_250:
            return dcl::ArucoDictionary::DICT_5X5_250;
        case ArucoDictionary::DICT_5X5_1000:
            return dcl::ArucoDictionary::DICT_5X5_1000;
        case ArucoDictionary::DICT_6X6_50:
            return dcl::ArucoDictionary::DICT_6X6_50;
        case ArucoDictionary::DICT_6X6_100:
            return dcl::ArucoDictionary::DICT_6X6_100;
        case ArucoDictionary::DICT_6X6_250:
            return dcl::ArucoDictionary::DICT_6X6_250;
        case ArucoDictionary::DICT_6X6_1000:
            return dcl::ArucoDictionary::DICT_6X6_1000;
        case ArucoDictionary::DICT_7X7_50:
            return dcl::ArucoDictionary::DICT_7X7_50;
        case ArucoDictionary::DICT_7X7_100:
            return dcl::ArucoDictionary::DICT_7X7_100;
        case ArucoDictionary::DICT_7X7_250:
            return dcl::ArucoDictionary::DICT_7X7_250;
        case ArucoDictionary::DICT_7X7_1000:
            return dcl::ArucoDictionary::DICT_7X7_1000;
        case ArucoDictionary::DICT_ARUCO_ORIGINAL:
            return dcl::ArucoDictionary::DICT_ARUCO_ORIGINAL;
        case ArucoDictionary::DICT_APRILTAG_16h5:
            return dcl::ArucoDictionary::DICT_APRILTAG_16h5;
        case ArucoDictionary::DICT_APRILTAG_25h9:
            return dcl::ArucoDictionary::DICT_APRILTAG_25h9;
        case ArucoDictionary::DICT_APRILTAG_36h10:
            return dcl::ArucoDictionary::DICT_APRILTAG_36h10;
        case ArucoDictionary::DICT_APRILTAG_36h11:
            return dcl::ArucoDictionary::DICT_APRILTAG_36h11;
        default:
            throw std::invalid_argument("Unknown ArucoDictionary");
    }
}

dcl::MarkerSpec DclUtils::toDclMarkerSpec(const WorldConstraints& constraints) {
    dcl::MarkerSpec spec;
    switch(constraints.markerType) {
        case MarkerType::ARUCO:
            spec.type = dcl::MarkerType::ARUCO;
            spec.arucoDictionary = toDclArucoDictionary(constraints.arucoDictionary);
            return spec;
        case MarkerType::LUXONIS:
            spec.type = dcl::MarkerType::LUXONIS;
            spec.luxonisMinRadiusPx = kMinMarkerSizePx / 2.0;
            return spec;
    }
    throw std::invalid_argument("DynamicCalibration: marker type " + toString(constraints.markerType) + " has no detector");
}

double DclUtils::markerSizePx(MarkerType type, const dcl::MarkerDetection& detection) {
    const auto distance = [](const dcl::Point2& a, const dcl::Point2& b) { return std::hypot(a[0] - b[0], a[1] - b[1]); };
    double size = std::numeric_limits<double>::infinity();
    switch(type) {
        case MarkerType::ARUCO:
            if(detection.corners.size() != 4) {
                return 0.0;
            }
            for(size_t idx = 0; idx < 4; ++idx) {
                size = std::min(size, distance(detection.corners[idx], detection.corners[(idx + 1) % 4]));
            }
            return size;
        case MarkerType::LUXONIS:
            if(detection.outerEdge.empty()) {
                return 0.0;
            }
            for(const auto& point : detection.outerEdge) {
                size = std::min(size, 2.0 * distance(point, detection.center));
            }
            return size;
    }
    return 0.0;
}

dcl::Result<std::map<int32_t, dcl::MarkerDetection>> DclUtils::detectConfiguredMarkers(const dcl::ImageData& image,
                                                                                       const WorldConstraints& constraints,
                                                                                       std::map<int32_t, double>* tooSmall) {
    using Found = std::map<int32_t, dcl::MarkerDetection>;
    auto detections = dcl::detectMarkers(image, toDclMarkerSpec(constraints));
    if(!detections.passed()) {
        return dcl::Result<Found>::error(detections.errorCode);
    }
    Found found;
    const auto wanted = utility::referencedMarkerIds(constraints);
    std::set<int32_t> ambiguous;
    for(const auto& detection : detections.value) {
        if(!std::binary_search(wanted.begin(), wanted.end(), detection.id) || ambiguous.count(detection.id) != 0) {
            continue;
        }
        const auto sizePx = markerSizePx(constraints.markerType, detection);
        if(sizePx < kMinMarkerSizePx) {
            if(tooSmall) {
                auto& recorded = (*tooSmall)[detection.id];
                recorded = std::max(recorded, sizePx);
            }
            continue;
        }
        if(found.count(detection.id) != 0) {
            found.erase(detection.id);
            ambiguous.insert(detection.id);
            continue;
        }
        found[detection.id] = detection;
    }
    return dcl::Result<Found>::ok(std::move(found));
}

MarkerOutline DclUtils::toMarkerOutline(const dcl::MarkerDetection& detection) {
    const auto toFloats = [](const std::vector<dcl::Point2>& points) {
        std::vector<std::array<float, 2>> converted;
        converted.reserve(points.size());
        for(const auto& point : points) {
            converted.push_back({static_cast<float>(point[0]), static_cast<float>(point[1])});
        }
        return converted;
    };
    MarkerOutline outline;
    outline.corners = toFloats(detection.corners);
    outline.outerEdge = toFloats(detection.outerEdge);
    outline.innerEdge = toFloats(detection.innerEdge);
    return outline;
}

dcl::WorldConstraints DclUtils::buildWorldConstraints(const WorldConstraints& constraints,
                                                      const std::deque<MarkerObservationSet>& observationSets,
                                                      const std::function<std::shared_ptr<const dcl::CameraSensorHandle>(CameraBoardSocket)>& sensorForSocket,
                                                      WorldConstraintsSummary* summary) {
    dcl::WorldConstraints world;
    world.correctPrincipalPoints = constraints.correctPrincipalPoints;
    WorldConstraintsSummary counts;
    for(const auto& set : observationSets) {
        std::map<int32_t, size_t> pointIndexOfMarker;
        for(const auto& [markerId, centers] : set.centers) {
            dcl::WorldPoint point;
            for(const auto& [socket, center] : centers) {
                auto sensor = sensorForSocket(socket);
                if(!sensor) {
                    continue;
                }
                point.observations.push_back({sensor, {static_cast<double>(center[0]), static_cast<double>(center[1])}});
            }
            if(point.observations.size() < 2) {
                continue;
            }
            pointIndexOfMarker[markerId] = world.points.size();
            world.points.push_back(std::move(point));
        }
        if(pointIndexOfMarker.empty()) {
            continue;
        }
        ++counts.observationSets;
        for(const auto& distance : constraints.markerDistances) {
            const auto itA = pointIndexOfMarker.find(distance.markerA);
            const auto itB = pointIndexOfMarker.find(distance.markerB);
            if(itA == pointIndexOfMarker.end() || itB == pointIndexOfMarker.end()) {
                continue;
            }
            world.pointDistances.push_back({itA->second, itB->second, static_cast<double>(distance.distance)});
        }
        for(const auto& distance : constraints.socketDistances) {
            const auto it = pointIndexOfMarker.find(distance.marker);
            auto sensor = sensorForSocket(distance.socket);
            if(it == pointIndexOfMarker.end() || !sensor) {
                continue;
            }
            world.sensorDistances.push_back({it->second, sensor, static_cast<double>(distance.distance)});
        }
        for(const auto& size : constraints.markerSizes) {
            const auto it = pointIndexOfMarker.find(size.marker);
            const auto outlines = set.outlines.find(size.marker);
            if(it == pointIndexOfMarker.end() || outlines == set.outlines.end()) {
                continue;
            }
            const auto& centers = set.centers.at(size.marker);
            for(const auto& [socket, outline] : outlines->second) {
                auto sensor = sensorForSocket(socket);
                const auto center = centers.find(socket);
                if(!sensor || center == centers.end()) {
                    continue;
                }
                const auto toPoints = [](const std::vector<std::array<float, 2>>& points) {
                    std::vector<dcl::Point2> converted;
                    converted.reserve(points.size());
                    for(const auto& point : points) {
                        converted.push_back({static_cast<double>(point[0]), static_cast<double>(point[1])});
                    }
                    return converted;
                };
                dcl::MarkerDetection detection;
                detection.id = size.marker;
                detection.center = {static_cast<double>(center->second[0]), static_cast<double>(center->second[1])};
                detection.corners = toPoints(outline.corners);
                detection.outerEdge = toPoints(outline.outerEdge);
                detection.innerEdge = toPoints(outline.innerEdge);
                world.markerSizes.push_back({it->second, sensor, toDclMarkerSpec(constraints).type, std::move(detection), static_cast<double>(size.size)});
            }
        }
    }
    counts.points = world.points.size();
    counts.pointDistances = world.pointDistances.size();
    counts.sensorDistances = world.sensorDistances.size();
    counts.markerSizes = world.markerSizes.size();
    if(summary) {
        *summary = counts;
    }
    return world;
}

CoverageData::MarkerCoverage DclUtils::markerCoverage(const WorldConstraints& constraints,
                                                      const MarkerObservationSet& observations,
                                                      const std::map<int32_t, float>& tooSmallPx,
                                                      size_t observationSets) {
    CoverageData::MarkerCoverage coverage;
    coverage.requiredMarkers = utility::referencedMarkerIds(constraints);
    size_t seenByTwo = 0;
    for(const auto id : coverage.requiredMarkers) {
        const auto it = observations.centers.find(id);
        if(it != observations.centers.end()) {
            auto& sockets = coverage.seenBy[id];
            for(const auto& [socket, center] : it->second) {
                sockets.push_back(socket);
            }
        }
        if(it != observations.centers.end() && it->second.size() >= 2) {
            ++seenByTwo;
        } else {
            coverage.missingMarkers.push_back(id);
        }
    }
    coverage.tooSmallPx = tooSmallPx;
    coverage.markersAcquired = coverage.requiredMarkers.empty() ? 1.0f : static_cast<float>(seenByTwo) / static_cast<float>(coverage.requiredMarkers.size());
    coverage.accepted = coverage.missingMarkers.empty();
    coverage.observationSets = static_cast<uint32_t>(observationSets);
    return coverage;
}

#define DCL_PERSPECTIVE_DISTORTION_SIZE (14)
#define DCL_FISHEYE_DISTORTION_SIZE (4)

std::shared_ptr<dcl::CameraCalibrationHandle> DclUtils::createDclCalibration(const std::array<std::array<float, 3>, 3>& cameraMatrix,
                                                                             const std::vector<float>& distortionCoefficients,
                                                                             const std::vector<std::vector<float>>& rotationMatrix,
                                                                             const std::vector<float>& translationVector,
                                                                             const CameraModel distortionModel) {
    dcl::scalar_t cameraMatrixArr[9];
    dcl::scalar_t rvec[3];
    dcl::scalar_t tvec[3];

    for(int i = 0; i < 3; ++i) {
        for(int j = 0; j < 3; ++j) {
            cameraMatrixArr[i * 3 + j] = static_cast<dcl::scalar_t>(cameraMatrix[i][j]);
        }
    }

    std::vector<float> rvecVec = matrix::rotationMatrixToVector(rotationMatrix);
    for(int i = 0; i < 3; ++i) {
        rvec[i] = static_cast<dcl::scalar_t>(rvecVec[i]);
    }

    for(int i = 0; i < 3; ++i) {
        tvec[i] = static_cast<dcl::scalar_t>(translationVector[i]);
    }

    dcl::distortion_t dclDistortion;
    if(distortionModel == dai::CameraModel::Perspective) {
        dcl::scalar_t distortion[DCL_PERSPECTIVE_DISTORTION_SIZE] = {0};
        for(size_t i = 0; i < std::min<size_t>(DCL_PERSPECTIVE_DISTORTION_SIZE, distortionCoefficients.size()); ++i) {  // missing coefficients are zero
            distortion[i] = static_cast<dcl::scalar_t>(distortionCoefficients[i]);
        }
        dclDistortion = dcl::PerspectiveDistortion::fromArray(distortion);
    } else if(distortionModel == dai::CameraModel::Fisheye) {
        dcl::scalar_t distortion[DCL_FISHEYE_DISTORTION_SIZE] = {0};
        for(size_t i = 0; i < std::min<size_t>(DCL_FISHEYE_DISTORTION_SIZE, distortionCoefficients.size()); ++i) {  // missing coefficients are zero
            distortion[i] = static_cast<dcl::scalar_t>(distortionCoefficients[i]);
        }
        dclDistortion = dcl::FisheyeDistortion::fromArray(distortion);
    } else {
        throw std::runtime_error("Unsupported distortion model");
    }
    return std::make_shared<dcl::CameraCalibrationHandle>(rvec, tvec, cameraMatrixArr, dclDistortion);
}

std::vector<float> distortionToVector(const dcl::distortion_t& dist) {
    return std::visit(
        [](auto&& d) -> std::vector<float> {
            using T = std::decay_t<decltype(d)>;
            if constexpr(std::is_same_v<T, dcl::FisheyeDistortion>) {
                return std::vector<float>(std::begin(d.data), std::end(d.data));
            } else if constexpr(std::is_same_v<T, dcl::PerspectiveDistortion>) {
                return std::vector<float>(std::begin(d.data), std::end(d.data));
            }
        },
        dist);
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
dcl::ImageData DclUtils::cvMatToImageData(const cv::Mat& mat) {
    if(mat.empty()) {
        throw std::runtime_error("cv::Mat is empty");
    }

    dcl::ImageData img;
    img.width = static_cast<unsigned int>(mat.cols);
    img.height = static_cast<unsigned int>(mat.rows);

    int type = mat.type();
    switch(type) {
        case CV_8UC1:
            img.format = dcl::DCL_8UC1;
            break;
        case CV_8UC3:
            img.format = dcl::DCL_8UC3;
            break;
        default:
            throw std::runtime_error("Unsupported cv::Mat type: " + std::to_string(type));
    }
    const size_t rowBytes = static_cast<size_t>(mat.cols) * mat.elemSize();
    img.data.resize(static_cast<size_t>(mat.rows) * rowBytes);
    for(int row = 0; row < mat.rows; ++row) {
        std::memcpy(img.data.data() + static_cast<size_t>(row) * rowBytes, mat.ptr(row), rowBytes);
    }

    return img;
}
#endif

float sampsonErrorScalePx(const std::vector<std::vector<float>>& intrinsics) {
    return 0.5f * (std::abs(intrinsics.at(0).at(0)) + std::abs(intrinsics.at(1).at(1)));
}

float sampsonErrorToPixels(float sampsonErrorNormalized, float sampsonErrorScalePixels) {
    return sampsonErrorNormalized * sampsonErrorScalePixels;
}

void DynamicCalibration::setCalibration(const CalibrationHandler& handler, bool flash) {
    logger->trace("Applying calibration to device");
    if(flash && getPlatform() != Platform::RVC4 && !handler.getEepromData().distortionRefinements.empty()) {
        logger->warn(
            "Applying calibration at runtime only: only RVC4 can store distortion refinements. To flash it, remove distortion refinements with "
            "CalibrationHandler::clearDistortionRefinement");
        flash = false;
    }
    std::vector<std::vector<std::vector<float>>> updatedIntrinsics;
    if(properties.worldConstraints && properties.worldConstraints->correctPrincipalPoints) {
        detail::requireStoredCalibrationResolutions(calibrationHandler, handler);
        updatedIntrinsics.reserve(connectedSensors.size());
        for(const auto& sensor : connectedSensors) {
            updatedIntrinsics.push_back(detail::updatedStreamIntrinsics(sensor.intrinsics, sensor.socket, calibrationHandler, handler));
        }
    }

    std::vector<std::shared_ptr<dcl::CameraCalibrationHandle>> dclCalibrations;
    dclCalibrations.reserve(connectedSensors.size() + auxiliarySensors.size());
    for(size_t i = 0; i < connectedSensors.size(); ++i) {
        const auto& sensor = connectedSensors[i];
        const auto& intrinsics = updatedIntrinsics.empty() ? sensor.intrinsics : updatedIntrinsics[i];
        dclCalibrations.push_back(
            DclUtils::convertDaiCalibrationToDcl(handler, daiSocketBase, sensor.socket, intrinsics, sensor.distortion, sensor.distortionModel));
    }
    for(const auto& sensor : auxiliarySensors) {
        dclCalibrations.push_back(
            DclUtils::convertDaiCalibrationToDcl(handler, daiSocketBase, sensor.socket, sensor.intrinsics, sensor.distortion, sensor.distortionModel));
    }

    std::exception_ptr flashError;
    try {
        applyCalibration(handler, flash);
    } catch(const CalibrationFlashError&) {
        flashError = std::current_exception();
    }
    for(size_t i = 0; i < updatedIntrinsics.size(); ++i) {
        connectedSensors.at(i).intrinsics = std::move(updatedIntrinsics[i]);
    }
    calibrationHandler = handler;

    size_t index = 0;
    for(const auto* sensors : {&connectedSensors, &auxiliarySensors}) {
        for(const auto& sensor : *sensors) {
            pimplDCL->dynCalibImpl.setCalibration(sensor.sensorDcl, dclCalibrations[index++]);
        }
    }

    if(flashError) std::rethrow_exception(flashError);

    auto& telemetryState = *pimplDCL->telemetryAggregateState;
    std::lock_guard<std::mutex> lock(telemetryState.mutex);
    telemetryState.applyResultCallbacks += 1;
}

void DynamicCalibration::computeMetrics(const CalibrationHandler& handler) {
    auto metrics = std::make_shared<CalibrationMetrics>();
    std::vector<std::shared_ptr<const dcl::CameraSensorHandle>> sensors;
    sensors.reserve(connectedSensors.size());
    for(const auto& sensor : connectedSensors) {
        sensors.push_back(sensor.sensorDcl);
    }

    std::vector<std::shared_ptr<const dcl::CameraCalibrationHandle>> calibrations;
    calibrations.reserve(connectedSensors.size());
    try {
        for(const auto& sensor : connectedSensors) {
            const auto intrinsics = (properties.worldConstraints && properties.worldConstraints->correctPrincipalPoints)
                                        ? detail::updatedStreamIntrinsics(sensor.intrinsics, sensor.socket, calibrationHandler, handler)
                                        : sensor.intrinsics;
            calibrations.push_back(
                DclUtils::convertDaiCalibrationToDcl(handler, daiSocketBase, sensor.socket, intrinsics, sensor.distortion, sensor.distortionModel));
        }
    } catch(const std::exception& ex) {
        logger->warn("Could not compare calibration in the observed stream: {}", ex.what());
        metricsOutput.send(metrics);
        return;
    }

    auto dataConfidence = pimplDCL->dynCalibImpl.computeDataConfidence(sensors);
    metrics->dataConfidence = dataConfidence.passed() ? dataConfidence.value : 0.0;

    auto calibrationConfidence = pimplDCL->dynCalibImpl.computeCalibrationConfidence(calibrations, sensors);
    metrics->calibrationConfidence = calibrationConfidence.passed() ? calibrationConfidence.value : 0.0;
    metricsOutput.send(metrics);

    auto& telemetryState = *pimplDCL->telemetryAggregateState;
    std::lock_guard<std::mutex> lock(telemetryState.mutex);
    telemetryState.metricsResultCallbacks += 1;
}

DynamicCalibration::ErrorCode DynamicCalibration::runCalibration(const dai::CalibrationHandler& currentHandler,
                                                                 const bool force,
                                                                 const bool keepCameraCenters) {
    dcl::PerformanceMode pm = force ? dcl::PerformanceMode::SKIP_CHECKS : DclUtils::daiPerformanceModeToDclPerformanceMode(performanceMode);
    logger->trace("Running calibration (force={} mode={})", force, static_cast<int>(pm));

    std::vector<std::shared_ptr<const dcl::CameraSensorHandle>> syncedSensors;
    syncedSensors.reserve(connectedSensors.size());
    for(const auto& sensor : connectedSensors) {
        syncedSensors.push_back(sensor.sensorDcl);
    }

    std::vector<dcl::EdgeBaseline> keptBaselineEdges;
    if(!keepCameraCenters) {
        if(connectedSensors.size() > 2) {
            keptBaselineEdges.reserve(socketsInHandler.size() > 0 ? socketsInHandler.size() - 1 : 0);
            for(size_t idx = 0; idx + 1 < socketsInHandler.size(); ++idx) {
                const auto* sensorAInChain = findConnectedSensor(socketsInHandler[idx]);
                const auto* sensorBInChain = findConnectedSensor(socketsInHandler[idx + 1]);
                if(sensorAInChain == nullptr || sensorBInChain == nullptr) {
                    continue;
                }
                if(!sensorAInChain->sensorDcl || !sensorBInChain->sensorDcl) {
                    auto result = std::make_shared<DynamicCalibrationResult>("DynamicCalibration sensors were not initialized.");
                    calibrationOutput.send(result);
                    return DynamicCalibration::ErrorCode::CALIBRATION_FAILED;
                }

                const auto* connectedSensorsBegin = connectedSensors.data();
                const auto sensorIndexA = static_cast<std::size_t>(sensorAInChain - connectedSensorsBegin);
                const auto sensorIndexB = static_cast<std::size_t>(sensorBInChain - connectedSensorsBegin);
                const auto baselineLength =
                    static_cast<double>(currentHandler.getBaselineDistance(sensorAInChain->socket, sensorBInChain->socket, true, LengthUnit::METER));
                keptBaselineEdges.push_back({sensorIndexA, sensorIndexB, baselineLength});
            }
        }
    }
    const auto reportCalibrationFailure = [this](const std::string& message) {
        calibrationOutput.send(std::make_shared<DynamicCalibrationResult>(message));
        auto& telemetryState = *pimplDCL->telemetryAggregateState;
        std::lock_guard<std::mutex> lock(telemetryState.mutex);
        telemetryState.calibrationResultCallbacks += 1;
        telemetryState.failedCalibrations += 1;
        return DynamicCalibration::ErrorCode::CALIBRATION_FAILED;
    };

    dcl::WorldConstraints worldConstraints;
    if(properties.worldConstraints && !markerObservations.empty()) {
        const auto sensorForSocket = [this](CameraBoardSocket socket) -> std::shared_ptr<const dcl::CameraSensorHandle> {
            if(const auto* sensor = findConnectedSensor(socket)) {
                return sensor->sensorDcl;
            }
            for(const auto& sensor : auxiliarySensors) {
                if(sensor.socket == socket) {
                    return sensor.sensorDcl;
                }
            }
            return nullptr;
        };
        DclUtils::WorldConstraintsSummary summary;
        worldConstraints = DclUtils::buildWorldConstraints(*properties.worldConstraints, markerObservations, sensorForSocket, &summary);
        logger->info("Marker constraints: {} frame sets, {} scene points, {} marker distances, {} socket distances, {} marker sizes",
                     summary.observationSets,
                     summary.points,
                     summary.pointDistances,
                     summary.sensorDistances,
                     summary.markerSizes);
        if(summary.pointDistances + summary.sensorDistances + summary.markerSizes == 0) {
            worldConstraints = dcl::WorldConstraints();
            warnMetricReferenceMissing("the markers seen by two cameras have no configured distance or size between them");
        }
    } else if(properties.worldConstraints) {
        warnMetricReferenceMissing("no configured marker has been seen by two cameras yet");
    }

    auto dclResult = pimplDCL->dynCalibImpl.findNewCalibration(
        syncedSensors, pm, keepCameraCenters, keptBaselineEdges, pimplDCL->perpendicularOpticalAxis, worldConstraints);
    if(!dclResult.passed()) {
        if(isExpectedCalibrationInfoMessage(dclResult.errorMessage())) {
            logger->info("Calibration failed: {}", dclResult.errorMessage());
        } else {
            logger->warn("Calibration failed: {}", dclResult.errorMessage());
        }
        return reportCalibrationFailure(dclResult.errorMessage());
    }

    if(dclResult.value.calibrations.size() != syncedSensors.size()) {
        auto result = std::make_shared<DynamicCalibrationResult>("DCL returned calibration count mismatch.");
        calibrationOutput.send(result);
        return DynamicCalibration::ErrorCode::CALIBRATION_FAILED;
    }

    std::map<CameraBoardSocket, std::vector<std::vector<float>>> calibratedPoses;
    std::map<CameraBoardSocket, detail::ObservedIntrinsicsUpdate> intrinsicsUpdates;
    for(size_t idx = 0; idx < connectedSensors.size(); ++idx) {
        calibratedPoses.emplace(connectedSensors[idx].socket, DclUtils::calibrationHandleToTransform(dclResult.value.calibrations[idx]));
        if(worldConstraints.correctPrincipalPoints) {
            intrinsicsUpdates.emplace(connectedSensors[idx].socket,
                                      detail::ObservedIntrinsicsUpdate{connectedSensors[idx].intrinsics,
                                                                       DclUtils::calibrationHandleToCameraMatrix(dclResult.value.calibrations[idx])});
        }
    }
    if(!worldConstraints.empty()) {
        const auto cameraCenter = [](std::vector<std::vector<float>> baseToCamera) {
            matrix::invertSe3Matrix4x4InPlace(baseToCamera);
            return matrix::extractTranslationVector(baseToCamera);
        };
        for(const auto& [sensorPair, rotationChange] : dclResult.value.pairwiseRotationDifference) {
            const auto sensorA =
                std::find_if(connectedSensors.begin(), connectedSensors.end(), [&](const ConnectedSensor& s) { return s.sensorDcl == sensorPair.first; });
            const auto sensorB =
                std::find_if(connectedSensors.begin(), connectedSensors.end(), [&](const ConnectedSensor& s) { return s.sensorDcl == sensorPair.second; });
            if(sensorA == connectedSensors.end() || sensorB == connectedSensors.end() || rotationChange.size() < 3) {
                continue;
            }
            const auto centerA = cameraCenter(calibratedPoses.at(sensorA->socket));
            const auto centerB = cameraCenter(calibratedPoses.at(sensorB->socket));
            const float baseline = std::sqrt((centerA[0] - centerB[0]) * (centerA[0] - centerB[0]) + (centerA[1] - centerB[1]) * (centerA[1] - centerB[1])
                                             + (centerA[2] - centerB[2]) * (centerA[2] - centerB[2]));
            logger->info("Marker constraints: {}-{} relative rotation changed by ({:.4f}, {:.4f}, {:.4f}) deg, baseline kept at {:.4f} m",
                         toString(sensorA->socket),
                         toString(sensorB->socket),
                         rotationChange[0],
                         rotationChange[1],
                         rotationChange[2],
                         baseline);
        }
    }

    const bool hasUnobservedCameras = calibratedPoses.size() < socketsInHandler.size();  // Factory EEPROM is needed only for cameras that DCL did not observe
    std::vector<StereoPair> stereoPairs;
    if(hasUnobservedCameras) {
        if(!pimplDCL->factoryCalibration) {
            try {
                pimplDCL->factoryCalibration = readFactoryCalibration();
            } catch(const std::exception& ex) {
                return reportCalibrationFailure(std::string("Failed to read factory calibration from EEPROM: ") + ex.what());
            }
        }
        stereoPairs = getStereoPairs();  // Never throws: empty when no calibration; assembleDynamicCalibration() reports it
    }

    CalibrationHandler newCalibrationHandler;
    try {
        newCalibrationHandler = detail::assembleDynamicCalibration(currentHandler,
                                                                   pimplDCL->factoryCalibration.value_or(CalibrationHandler{}),
                                                                   socketsInHandler,
                                                                   calibratedPoses,
                                                                   std::holds_alternative<HousingCoordinateSystem>(daiSocketBase),
                                                                   stereoPairs,
                                                                   getPlatform(),
                                                                   intrinsicsUpdates);
    } catch(const std::exception& ex) {
        return reportCalibrationFailure(std::string("Failed to assemble calibration: ") + ex.what());
    }

    CalibrationQuality::Data qualityData{};
    if(!connectedSensors.empty()) {
        const auto& referenceSensor = connectedSensors.front();
        const auto sampsonErrorScalePixels = sampsonErrorScalePx(referenceSensor.intrinsics);
        qualityData.sampsonErrorCurrent = sampsonErrorToPixels(static_cast<float>(dclResult.value.sampsonErrorCurrent), sampsonErrorScalePixels);
        qualityData.sampsonErrorNew = sampsonErrorToPixels(static_cast<float>(dclResult.value.sampsonErrorNew), sampsonErrorScalePixels);
    }

    if(!worldConstraints.empty()) {
        std::string mismatch;
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        try {
            std::map<CameraBoardSocket, detail::ObservationCamera> cameras;
            for(const auto& sensor : connectedSensors) {
                const auto updated = intrinsicsUpdates.find(sensor.socket);
                const auto& obsIntrinsics = (updated != intrinsicsUpdates.end()) ? updated->second.after : sensor.intrinsics;
                cameras.emplace(sensor.socket, detail::ObservationCamera{obsIntrinsics, sensor.distortion, sensor.distortionModel});
            }
            detail::PrincipalPointValidationSummary ppSummary;
            const auto residuals = detail::worldConstraintResiduals(*properties.worldConstraints,
                                                                    markerObservations,
                                                                    newCalibrationHandler,
                                                                    connectedSensors.front().socket,
                                                                    cameras,
                                                                    worldConstraints.correctPrincipalPoints ? &ppSummary : nullptr);
            const double markerScale = (worldConstraints.correctPrincipalPoints && ppSummary.solvedMarkerScale && *ppSummary.solvedMarkerScale > 0.0)
                                           ? *ppSummary.solvedMarkerScale
                                           : 1.0;
            if(worldConstraints.correctPrincipalPoints) {
                if(ppSummary.solvedMarkerScale) {
                    logger->info("Marker constraints (principal-point mode): solved printed marker size scale {:.4f} ({:+.2f}% vs typed)",
                                 *ppSummary.solvedMarkerScale,
                                 (*ppSummary.solvedMarkerScale - 1.0) * 100.0);
                }
                if(!ppSummary.placementWarning.empty()) {
                    logger->warn("Marker constraints (principal-point mode): {}", ppSummary.placementWarning);
                }
            }
            for(const auto& residual : residuals) {
                const double scale = residual.isMarkerSize ? markerScale : 1.0;
                logger->debug("Marker constraints: {} configured {:.4f} m (expected {:.4f} m), reconstructed {}",
                              residual.what,
                              residual.configured,
                              residual.configured * scale,
                              residual.measured ? fmt::format("{:.4f} m", *residual.measured) : std::string("not available"));
                if(residual.fits(scale)) continue;
                if(!mismatch.empty()) mismatch += "; ";
                mismatch +=
                    residual.measured
                        ? fmt::format(
                              "{} is configured as {:.3f} m but is {:.3f} m in the calibrated result", residual.what, residual.configured, *residual.measured)
                        : fmt::format("{} could not be reconstructed from the marker observations", residual.what);
            }
        } catch(const std::exception& ex) {
            mismatch = std::string("constraint validation failed: ") + ex.what();
        }
#else
        logger->debug("Marker constraints: built without OpenCV support, the measurements are not compared with the calibrated result");
#endif
        if(mismatch.empty() && !connectedSensors.empty()) {
            const auto currentPx = qualityData.sampsonErrorCurrent;
            const auto newPx = qualityData.sampsonErrorNew;
            if(detail::epipolarErrorContradictsConstraints(currentPx, newPx)) {
                mismatch = fmt::format("the epipolar error of the image features changes from {:.2f} px to {:.2f} px", currentPx, newPx);
            }
        }
        if(!mismatch.empty()) {
            const auto message = "World constraints could not be validated: " + mismatch + ". Check the measured values (meters), marker ids and sockets";
            warnConstraintMismatch(message);
            return reportCalibrationFailure(message);
        }
    }

    std::map<const dcl::CameraSensorHandle*, CameraBoardSocket> sensorHandleToSocket;
    for(const auto& sensor : connectedSensors) {
        if(sensor.sensorDcl) {
            sensorHandleToSocket.emplace(sensor.sensorDcl.get(), sensor.socket);
        }
    }

    for(const auto& [sensorPair, rotationChange] : dclResult.value.pairwiseRotationDifference) {
        if(!sensorPair.first || !sensorPair.second) continue;

        const auto socket1It = sensorHandleToSocket.find(sensorPair.first.get());
        const auto socket2It = sensorHandleToSocket.find(sensorPair.second.get());
        if(socket1It == sensorHandleToSocket.end() || socket2It == sensorHandleToSocket.end()) continue;

        const auto socketPair = std::make_pair(socket1It->second, socket2It->second);
        qualityData.pairwiseRotationDifference[socketPair] = rotationChange;

        if(leftQueueSocket && rightQueueSocket
           && ((socketPair.first == *leftQueueSocket && socketPair.second == *rightQueueSocket)
               || (socketPair.first == *rightQueueSocket && socketPair.second == *leftQueueSocket))) {
            const auto copyCount = std::min(qualityData.rotationChange.size(), rotationChange.size());
            std::copy_n(rotationChange.begin(), copyCount, qualityData.rotationChange.begin());
        }
    }

    DynamicCalibrationResult::Data resultData{};
    resultData.newCalibration = newCalibrationHandler;
    resultData.currentCalibration = currentHandler;
    resultData.calibrationDifference = qualityData;
    resultData.dataConfidence = dclResult.value.dataConfidence;

    auto result = std::make_shared<DynamicCalibrationResult>(resultData, dclResult.errorMessage());
    calibrationOutput.send(result);
    auto& telemetryState = *pimplDCL->telemetryAggregateState;
    {
        std::lock_guard<std::mutex> lock(telemetryState.mutex);
        telemetryState.calibrationResultCallbacks += 1;
    }
    addDynamicCalibrationResultTelemetry(telemetryState, qualityData);
    return DynamicCalibration::ErrorCode::OK;
}

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
DynamicCalibration::ErrorCode DynamicCalibration::runLoadImage(const bool blocking) {
    std::shared_ptr<dai::MessageGroup> inSyncGroup;
    logger->trace("Attempting to load synced image set (blocking={})", blocking);
    if(!blocking) {
        inSyncGroup = syncInput.tryGet<dai::MessageGroup>();
    } else {
        slept = true;
        inSyncGroup = syncInput.get<dai::MessageGroup>();
    }
    if(!inSyncGroup) {
        return DynamicCalibration::ErrorCode::EMPTY_IMAGE_QUEUE;
    }

    dcl::DeviceImageList images;
    images.reserve(names.size());

    dcl::timestamp_t timestamp = 0;
    bool timestampInitialized = false;

    for(size_t idx = 0; idx < names.size(); ++idx) {
        const auto& sensor = connectedSensors[idx];
        const auto frame = inSyncGroup->get<dai::ImgFrame>(names[idx]);
        if(!frame) {
            logger->trace("Missing image '{}' in MessageGroup", names[idx]);
            return DynamicCalibration::ErrorCode::MISSING_IMAGE;
        }

        const auto& transform = frame->getTransformation();
        const auto intrinsics = transform.getIntrinsicMatrix();
        constexpr float metadataTolerancePx = 0.001f;
        const auto activeIntrinsics = matrix::vectorMatrixToMatrix3x3(sensor.intrinsics);
        if(static_cast<CameraBoardSocket>(frame->getInstanceNum()) != sensor.socket
           || std::make_pair(static_cast<int>(frame->getWidth()), static_cast<int>(frame->getHeight())) != sensor.resolution
           || transform.getSourceSize() != sensor.streamGeometry.getSourceSize() || transform.getSize() != sensor.streamGeometry.getSize()
           || !matrix::mateq(transform.getMatrix(), sensor.streamGeometry.getMatrix()) || !detail::hasFiniteStreamIntrinsics(intrinsics)
           || (!matrix::mateq(intrinsics, sensor.streamGeometry.getIntrinsicMatrix(), metadataTolerancePx)
               && !matrix::mateq(intrinsics, activeIntrinsics, metadataTolerancePx))
           || transform.getDistortionModel() != sensor.distortionModel || transform.getDistortionCoefficients() != sensor.distortion) {
            const auto message =
                fmt::format("DynamicCalibration image geometry changed for {}. Restart the pipeline with a fixed unrectified stream.", toString(sensor.socket));
            logger->warn("{}", message);
            coverageOutput.send(std::make_shared<CoverageData>());
            calibrationOutput.send(std::make_shared<DynamicCalibrationResult>(message));
            return ErrorCode::IMAGE_GEOMETRY_CHANGED;
        }

        if(!timestampInitialized) {
            timestamp = static_cast<dcl::timestamp_t>(frame->getTimestamp().time_since_epoch().count());
            timestampInitialized = true;
        }

        const cv::Mat cvFrame = utility::getCvFrameView(*frame);
        images.emplace_back(sensor.sensorDcl, DclUtils::cvMatToImageData(cvFrame));
    }

    std::optional<MarkerObservationSet> pendingObservations;
    if(properties.worldConstraints) {
        MarkerObservationSet observations;
        std::map<int32_t, float> tooSmallPx;
        for(size_t idx = 0; idx < images.size(); ++idx) {
            std::map<int32_t, double> tooSmall;
            auto detected = DclUtils::detectConfiguredMarkers(images[idx].second, *properties.worldConstraints, &tooSmall);
            for(const auto& [markerId, sizePx] : tooSmall) {
                auto& recorded = tooSmallPx[markerId];
                recorded = std::max(recorded, static_cast<float>(sizePx));
                if(markerSizeWarningIssued.insert(markerId).second) {
                    logger->warn(
                        "Marker {} is only {:.1f} px across in {}, below the {:.0f} px minimum, and is ignored: move the camera closer or print it larger",
                        markerId,
                        sizePx,
                        toString(connectedSensors[idx].socket),
                        DclUtils::kMinMarkerSizePx);
                }
            }
            if(!detected.passed()) {
                if(!markerDetectionWarningIssued) {
                    logger->warn("Marker detection failed, world constraints are not applied: {}", detected.errorMessage());
                    markerDetectionWarningIssued = true;
                }
                continue;
            }
            for(const auto& [markerId, detection] : detected.value) {
                const auto socket = connectedSensors[idx].socket;
                observations.centers[markerId][socket] = {static_cast<float>(detection.center[0]), static_cast<float>(detection.center[1])};
                if(!properties.worldConstraints->markerSizes.empty()) {
                    observations.outlines[markerId][socket] = DclUtils::toMarkerOutline(detection);
                }
            }
        }
        lastMarkerCoverage = DclUtils::markerCoverage(*properties.worldConstraints, observations, tooSmallPx, markerObservations.size());
        trackMissingMarkers(lastMarkerCoverage->accepted);
        if(!lastMarkerCoverage->accepted) {
            logger->trace("Image set skipped, markers not seen by two cameras: {}", joinIds(lastMarkerCoverage->missingMarkers));
            return DynamicCalibration::ErrorCode::MARKERS_NOT_VISIBLE;
        }
        pendingObservations = std::move(observations);
    }

    auto loadResult = pimplDCL->dynCalibImpl.loadImages(images, timestamp);
    if(!loadResult.passed()) {
        logger->trace("Failed to load synced image set: {}", loadResult.errorMessage());
        return DynamicCalibration::ErrorCode::CALIBRATION_FAILED;
    }
    if(pendingObservations) {
        markerObservations.push_back(std::move(*pendingObservations));
        while(markerObservations.size() > DclUtils::kMaxMarkerObservationSets) {
            markerObservations.pop_front();
        }
        lastMarkerCoverage->observationSets = static_cast<uint32_t>(markerObservations.size());
    }

    return DynamicCalibration::ErrorCode::OK;
}
#endif

DynamicCalibration::ErrorCode DynamicCalibration::computeCoverage() {
    if(connectedSensors.size() < 2) {
        logger->error("DynamicCalibration requires at least 2 connected sensors.");
        return DynamicCalibration::ErrorCode::CALIBRATION_FAILED;
    }

    std::vector<std::shared_ptr<const dcl::CameraSensorHandle>> sensors;
    sensors.reserve(connectedSensors.size());
    for(const auto& sensor : connectedSensors) {
        sensors.push_back(sensor.sensorDcl);
    }
    auto resultCoverage = pimplDCL->dynCalibImpl.computeCoverage(sensors, DclUtils::daiPerformanceModeToDclPerformanceMode(performanceMode));

    if(!resultCoverage.passed()) {
        throw std::runtime_error("Coverage check failed!");
    }

    auto& coverage = resultCoverage.value;
    auto coverageResult = std::make_shared<CoverageData>();

    const auto coverageCount = std::min(connectedSensors.size(), coverage.coveragesPerCell.size());
    for(size_t idx = 0; idx < coverageCount; ++idx) {
        coverageResult->coveragePerCell[connectedSensors[idx].socket] = coverage.coveragesPerCell[idx];
    }
    if(leftQueueSocket) {
        const auto leftCoverageIt = coverageResult->coveragePerCell.find(*leftQueueSocket);
        if(leftCoverageIt != coverageResult->coveragePerCell.end()) {
            coverageResult->coveragePerCellA = leftCoverageIt->second;
        }
    }
    if(rightQueueSocket) {
        const auto rightCoverageIt = coverageResult->coveragePerCell.find(*rightQueueSocket);
        if(rightCoverageIt != coverageResult->coveragePerCell.end()) {
            coverageResult->coveragePerCellB = rightCoverageIt->second;
        }
    }
    coverageResult->meanCoverage = coverage.meanCoverage;
    coverageResult->coverageAcquired = coverage.coverageAcquired;
    coverageResult->dataAcquired = coverage.dataAcquired;
    coverageResult->markers = lastMarkerCoverage;
    lastCoverageMessage = coverageResult;

    logger->trace("Computing coverage");

    coverageOutput.send(coverageResult);

    return DynamicCalibration::ErrorCode::OK;
}

void DynamicCalibration::reportMarkersNotVisible() {
    auto coverageResult = std::make_shared<CoverageData>();
    if(lastCoverageMessage) {
        coverageResult->coveragePerCellA = lastCoverageMessage->coveragePerCellA;
        coverageResult->coveragePerCellB = lastCoverageMessage->coveragePerCellB;
        coverageResult->coveragePerCell = lastCoverageMessage->coveragePerCell;
        coverageResult->meanCoverage = lastCoverageMessage->meanCoverage;
        coverageResult->coverageAcquired = lastCoverageMessage->coverageAcquired;
        coverageResult->dataAcquired = lastCoverageMessage->dataAcquired;
    }
    coverageResult->markers = lastMarkerCoverage;
    coverageOutput.send(coverageResult);

    std::string info = "Image set skipped: markers not seen by two cameras";
    if(lastMarkerCoverage) {
        info += ": " + joinIds(lastMarkerCoverage->missingMarkers);
        if(!lastMarkerCoverage->tooSmallPx.empty()) {
            std::vector<int32_t> small;
            for(const auto& [id, sizePx] : lastMarkerCoverage->tooSmallPx) {
                small.push_back(id);
            }
            info += " (too small: " + joinIds(small) + ")";
        }
    }
    calibrationOutput.send(std::make_shared<DynamicCalibrationResult>(info));
}

void DynamicCalibration::onStart() {  // Device reads run in Pipeline::start(): Pipeline::stop() closes the device without joining the node thread
    ensureInitialized();
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if(!device) {
        return;  // run() reports the missing device
    }
#endif
    {  // Perpendicular optical axis keeps the rectified frame stable
        std::string productName;
        std::string boardName;
        try {
            std::tie(productName, boardName) = getProductAndBoardName();
        } catch(const std::exception& ex) {
            logger->warn("DynamicCalibration could not read the device name, assuming a non-modular board: {}", ex.what());
        }
        pimplDCL->perpendicularOpticalAxis = !isModularCameraBoard(productName, boardName);
        logger->debug("DynamicCalibration perpendicular optical axis {} (product '{}', board '{}')",
                      pimplDCL->perpendicularOpticalAxis ? "enabled" : "disabled",
                      productName,
                      boardName);
    }

    calibrationHandler = device ? device->getCalibration() : getParentPipeline().getCalibrationData();
}

DynamicCalibration::ErrorCode DynamicCalibration::initializePipeline() {
    logger->trace("Initializing DynamicCalibration pipeline");

    auto inSyncGroup = syncInput.get<dai::MessageGroup>();
    if(!inSyncGroup) {
        return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
    }

    names.clear();
    names = inSyncGroup->getMessageNames();

    connectedSensors.clear();
    connectedSensors.reserve(names.size());

    socketsInHandler.clear();
    leftQueueSocket.reset();
    rightQueueSocket.reset();

    if(names.empty()) {
        logger->error("DynamicCalibration Sync node has no connected image inputs.");
        return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
    }

    if(names.size() < 2) {
        logger->error("DynamicCalibration requires at least 2 connected image inputs.");
        return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
    }

    auto eepromData = calibrationHandler.getEepromData();

    try {
        socketsInHandler = DclUtils::buildSocketConnection(eepromData);
    } catch(const std::exception& ex) {
        logger->error("Failed to build calibration socketConnection: {}", ex.what());
        return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
    }

    const auto housingCamera = eepromData.housingExtrinsics.toCameraSocket;
    if(housingCamera != CameraBoardSocket::AUTO && eepromData.cameraData.count(housingCamera) != 0) {
        daiSocketBase = HousingCoordinateSystem::AUTO;
    } else {
        if(housingCamera != CameraBoardSocket::AUTO) {
            logger->warn("Housing extrinsics point to camera {}, which has no calibration data. Using camera {} as the calibration base.",
                         toString(housingCamera),
                         toString(socketsInHandler.back()));
        }
        daiSocketBase = socketsInHandler.back();
    }

    for(const auto& name : names) {
        const auto frame = inSyncGroup->get<dai::ImgFrame>(name);

        if(!frame) {
            logger->error("Missing synced image '{}' during DynamicCalibration initialization.", name);
            return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
        }

        auto resolution = std::make_pair(static_cast<int>(frame->getWidth()), static_cast<int>(frame->getHeight()));

        const auto& transform = frame->getTransformation();
        const auto frameIntrinsics = transform.getIntrinsicMatrix();
        auto socket = static_cast<CameraBoardSocket>(frame->getInstanceNum());
        const bool correctPrincipalPoints = properties.worldConstraints && properties.worldConstraints->correctPrincipalPoints;
        if(correctPrincipalPoints
           && (!transform.isValid() || transform.getSize() != std::make_pair(static_cast<size_t>(resolution.first), static_cast<size_t>(resolution.second))
               || !detail::isSupportedDclStreamIntrinsics(frameIntrinsics))) {
            const auto message =
                fmt::format("Principal-point calibration for {} requires an unrectified camera stream with valid pixel geometry metadata.", toString(socket));
            logger->error("{}", message);
            calibrationOutput.send(std::make_shared<DynamicCalibrationResult>(message));
            return ErrorCode::PIPELINE_INITIALIZATION_FAILED;
        }

        if(eepromData.cameraData.count(socket) == 0) {
            logger->error("Missing calibration data for socket: {}", toString(socket));
            return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
        }

        const auto socketIt = std::find(socketsInHandler.begin(), socketsInHandler.end(), socket);
        if(socketIt == socketsInHandler.end()) {
            logger->error("Socket {} not found in calibration handler.", toString(socket));
            return DynamicCalibration::ErrorCode::PIPELINE_INITIALIZATION_FAILED;
        }

        connectedSensors.push_back({socket,
                                    matrix::matrix3x3ToVectorMatrix(frameIntrinsics),
                                    transform.getDistortionCoefficients(),
                                    transform.getDistortionModel(),
                                    resolution,
                                    nullptr,
                                    transform});

        if(name == leftInputName) {
            leftQueueSocket = socket;
        } else if(name == rightInputName) {
            rightQueueSocket = socket;
        }
    }

    logger->trace("Converting dai calibration to dcl");

    auto platform = getPlatform();
    if(platform == dai::Platform::RVC2 && !eepromData.stereoEnableDistortionCorrection && !oldCalibrationWarningIssued) {
        logger->trace("The calibration on the device is old (distortion correction is disabled), for optimal performance full re-calibration is recommended!");
        oldCalibrationWarningIssued = true;
    }
    pimplDCL->device = pimplDCL->dynCalibImpl.addDevice();
    for(auto& sensor : connectedSensors) {
        dcl::resolution_t resolutionDcl{static_cast<unsigned>(sensor.resolution.first), static_cast<unsigned>(sensor.resolution.second)};
        auto calibration = DclUtils::convertDaiCalibrationToDcl(
            calibrationHandler, daiSocketBase, sensor.socket, sensor.intrinsics, sensor.distortion, sensor.distortionModel);
        sensor.sensorDcl = pimplDCL->dynCalibImpl.addSensor(pimplDCL->device, calibration, resolutionDcl);
    }

    logger->trace("Added {} sensors to dynCalibImpl", connectedSensors.size());

    auxiliarySensors.clear();
    markerObservations.clear();
    if(properties.worldConstraints) {
        const auto auxiliaryResult = initializeAuxiliarySensors(eepromData);
        if(auxiliaryResult != DynamicCalibration::ErrorCode::OK) {
            return auxiliaryResult;
        }
    }

    return DynamicCalibration::ErrorCode::OK;
}

DynamicCalibration::ErrorCode DynamicCalibration::initializeAuxiliarySensors(const EepromData& eepromData) {
    const auto& constraints = *properties.worldConstraints;
    try {  // Throw, not log: an idle node would leave every loadImage / result read waiting forever
        constraints.validate();
    } catch(const std::exception& ex) {
        throw std::runtime_error(std::string("DynamicCalibration: invalid world constraints: ") + ex.what());
    }
    for(const auto socket : utility::referencedSockets(constraints)) {
        if(findConnectedSensor(socket) != nullptr) {
            continue;
        }
        const auto cameraIt = eepromData.cameraData.find(socket);
        if(cameraIt == eepromData.cameraData.end() || std::find(socketsInHandler.begin(), socketsInHandler.end(), socket) == socketsInHandler.end()) {
            std::string calibrated;
            for(const auto calibratedSocket : socketsInHandler) {
                calibrated += (calibrated.empty() ? "" : ", ") + toString(calibratedSocket);
            }
            throw std::runtime_error(
                fmt::format("DynamicCalibration: world constraints refer to socket {}, which has no calibration on this device (calibrated sockets: {})",
                            toString(socket),
                            calibrated.empty() ? "none" : calibrated));
        }
        const auto& info = cameraIt->second;
        ConnectedSensor sensor{socket,
                               info.intrinsicMatrix,
                               info.distortionCoeff,
                               info.cameraType,
                               std::make_pair(static_cast<int>(info.width), static_cast<int>(info.height)),
                               nullptr};
        dcl::resolution_t resolutionDcl{static_cast<unsigned>(std::max(1, sensor.resolution.first)),
                                        static_cast<unsigned>(std::max(1, sensor.resolution.second))};
        auto calibration = DclUtils::convertDaiCalibrationToDcl(
            calibrationHandler, daiSocketBase, sensor.socket, sensor.intrinsics, sensor.distortion, sensor.distortionModel);
        sensor.sensorDcl = pimplDCL->dynCalibImpl.addSensor(pimplDCL->device, calibration, resolutionDcl);
        auxiliarySensors.push_back(std::move(sensor));
        logger->debug("Marker constraints: socket {} is not an image input, using its current pose", toString(socket));
    }
    logger->info("Marker constraints active: {} markers, {} marker distances, {} socket distances, {} auxiliary sockets",
                 utility::referencedMarkerIds(constraints).size(),
                 constraints.markerDistances.size(),
                 constraints.socketDistances.size(),
                 auxiliarySensors.size());
    return DynamicCalibration::ErrorCode::OK;
}

DynamicCalibration::ErrorCode DynamicCalibration::evaluateCommand(const std::shared_ptr<DynamicCalibrationControl>& control) {
    using DC = DynamicCalibrationControl;

    const auto& cmd = control->command;

    if(std::holds_alternative<std::monostate>(cmd)) {
        logger->trace("Received UNSET Command");
        return ErrorCode::INVALID_COMMAND;
    }
    if(std::holds_alternative<DC::Commands::Calibrate>(cmd)) {
        const auto& c = std::get<DC::Commands::Calibrate>(cmd);
        logger->trace("Received Calibrate Command: force={}", c.force);
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->calibrateCommands += 1;
        }
        startCalibrationCommand.reset();  // stop the calibration if it is running
        return runCalibration(calibrationHandler, c.force, c.keepCameraCenters);
    } else if(std::holds_alternative<DC::Commands::CalibrationQuality>(cmd)) {
        const auto& c = std::get<DC::Commands::CalibrationQuality>(cmd);
        logger->trace("Received CalibrationQuality Command: force={}", c.force);
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->calibrationQualityCommands += 1;
        }
        logger->warn("CalibrationQuality command is deprecated and returns an empty result");
        qualityOutput.send(std::make_shared<CalibrationQuality>());
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::StartCalibration>(cmd)) {
        const auto& c = std::get<DC::Commands::StartCalibration>(cmd);
        logger->trace("Received StartCalibration Command");
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->startCalibrationCommands += 1;
        }
        startCalibrationCommand = c;
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::LoadImage>(cmd)) {
        logger->trace("Received LoadImage Command: blocking load with coverage computation");
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->loadImageCommands += 1;
        }
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        auto error = runLoadImage(true);
        if(error == ErrorCode::MARKERS_NOT_VISIBLE) {
            reportMarkersNotVisible();
        } else if(error != ErrorCode::IMAGE_GEOMETRY_CHANGED) {
            computeCoverage();
        }
        return error;
#else
        throw std::runtime_error("DynamicCalibrationNode was built without OpenCV support, cannot load images.");
#endif
    } else if(std::holds_alternative<DC::Commands::ApplyCalibration>(cmd)) {
        const auto& c = std::get<DC::Commands::ApplyCalibration>(cmd);
        logger->trace("Received ApplyCalibrationCommand: applying new calibration to device");
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->applyCalibrationCommands += 1;
        }
        try {
            setCalibration(c.calibration, c.flash);
        } catch(const std::exception& ex) {
            calibrationOutput.send(std::make_shared<DynamicCalibrationResult>(ex.what()));
            return ErrorCode::CALIBRATION_FAILED;
        }
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::StopCalibration>(cmd)) {
        logger->trace("Received StopCalibrationCommand: stopping calibration");
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->stopCalibrationCommands += 1;
        }
        startCalibrationCommand.reset();
        markersMissingSince.reset();
        markersMissingReportedAt.reset();
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::ResetData>(cmd)) {
        logger->trace("Received RemoveDataCommand: removing the data");
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->resetDataCommands += 1;
        }
        for(size_t i = 0; i < connectedSensors.size(); ++i) {
            for(size_t j = i + 1; j < connectedSensors.size(); ++j) {
                pimplDCL->dynCalibImpl.removeAllData(connectedSensors[i].sensorDcl, connectedSensors[j].sensorDcl);
            }
        }
        markerObservations.clear();
        lastMarkerCoverage.reset();
#ifdef __GLIBC__
        malloc_trim(0);  // Keep: gives the OS back the ~130 MB the library's threads freed; glibc alone holds it until exit
#endif
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
        syncInput.tryGetAll<dai::MessageGroup>();  // Drop frames queued before the reset; a device AutoCalibration cannot reach this queue
#endif
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::SetPerformanceMode>(cmd)) {
        const auto& c = std::get<DC::Commands::SetPerformanceMode>(cmd);
        logger->trace("Received SetPerformanceModeCommand: changing performance mode to {}", static_cast<int>(c.performanceMode));
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->setPerformanceModeCommands += 1;
        }
        performanceMode = c.performanceMode;
        return ErrorCode::OK;
    } else if(std::holds_alternative<DC::Commands::ComputeCalibrationMetrics>(cmd)) {
        logger->trace("Received ComputeCalibrationMetrics command");
        const auto& c = std::get<DC::Commands::ComputeCalibrationMetrics>(cmd);
        {
            std::lock_guard<std::mutex> lock(pimplDCL->telemetryAggregateState->mutex);
            pimplDCL->telemetryAggregateState->totalCommands += 1;
            pimplDCL->telemetryAggregateState->computeCalibrationMetricsCommands += 1;
        }
        computeMetrics(c.calibration);
        return ErrorCode::OK;
    }

    logger->trace("evaluateCommand: Received unknown/unhandled command type");
    return ErrorCode::INVALID_COMMAND;
}

DynamicCalibration::ErrorCode DynamicCalibration::doWork(std::chrono::steady_clock::time_point& previousLoadingAndCalibrationTime) {
    auto error = ErrorCode::OK;  // Expect everything is ok
    std::shared_ptr<DynamicCalibrationControl> calibrationCommand = nullptr;
    {
        auto blockEvent = this->inputBlockEvent();
        calibrationCommand = inputControl.tryGet<DynamicCalibrationControl>();
    }
    if(calibrationCommand) {
        error = evaluateCommand(calibrationCommand);
    }
    if(error != ErrorCode::OK) {  // test progress so far
        return error;
    }
    if(!startCalibrationCommand) {
        return error;
    }
    auto now = std::chrono::steady_clock::now();

    std::chrono::duration<float> elapsed = now - previousLoadingAndCalibrationTime;
    bool loadingAndCalibrationRequired = elapsed.count() > startCalibrationCommand->loadImagePeriod;
    if(loadingAndCalibrationRequired) {
        logger->trace("doWork() called. CalibrationRunning={}, elapsed={}s", true, elapsed.count());
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
        error = runLoadImage(true);
#else
        throw std::runtime_error("DynamicCalibrationNode was built without OpenCV support, cannot load images.");
#endif
    }

    if(error == ErrorCode::MARKERS_NOT_VISIBLE || error == ErrorCode::IMAGE_GEOMETRY_CHANGED) {
        if(error == ErrorCode::MARKERS_NOT_VISIBLE) reportMarkersNotVisible();
        previousLoadingAndCalibrationTime = std::chrono::steady_clock::now();
        return error;
    }
    if(error != ErrorCode::OK) {  // test progress so far
        return error;
    }
    if(loadingAndCalibrationRequired) {
        computeCoverage();
        previousLoadingAndCalibrationTime = std::chrono::steady_clock::now();
        error = runCalibration(calibrationHandler, false, startCalibrationCommand->keepCameraCenters);
        if(error == DynamicCalibration::ErrorCode::OK) {
            startCalibrationCommand.reset();
        }
    }

    return error;
}

void DynamicCalibration::run() {
    ensureInitialized();  // Firmware skips buildInternal(), so the DCL state is created here
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if(!device) {
        logger->error("Dynamic calibration node does not have access to any device.");
        return;
    }
#endif
    applyThreadPolicy(properties.threadPolicy, *logger);

    auto& telemetryState = *pimplDCL->telemetryAggregateState;
    {
        std::lock_guard<std::mutex> lock(telemetryState.mutex);
        telemetryState.telemetryDeviceId = device ? device->getTemporaryTelemetryDeviceId() : std::string{};
    }

    logger->trace("DynamicCalibration node started ");

    auto previousLoadingTimeFloat =
        std::chrono::steady_clock::now() + std::chrono::duration<float>(DynamicCalibrationControl::Commands::StartCalibration{}.calibrationPeriod);
    auto previousLoadingTime = std::chrono::time_point_cast<std::chrono::steady_clock::duration>(previousLoadingTimeFloat);
    auto initResult = initializePipeline();
    if(initResult != DynamicCalibration::ErrorCode::OK) {
        logger->error("DynamicCalibration initialization failed with error code {}", static_cast<int>(initResult));
        return;
    }
    if(device) {  // Via device: this thread must not own the pipeline, it could be the last owner
        utility::Telemetry::getInstance().event(
            *device,
            "depthai_dynamic_calibration_node_started",
            nlohmann::json{{"run_on_host", runOnHost()}, {"performance_mode", toString(performanceMode)}, {"connected_sensor_count", connectedSensors.size()}});
    }
    while(mainLoop()) {
        slept = false;
        doWork(previousLoadingTime);
        if(!slept) {
            std::this_thread::sleep_for(sleepingTime);
        }
    }
}

}  // namespace node
}  // namespace dai
