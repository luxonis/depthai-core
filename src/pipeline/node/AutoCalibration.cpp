#include "depthai/pipeline/node/AutoCalibration.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <pipeline/ThreadedNodeImpl.hpp>
#include <pipeline/datatype/MessageGroup.hpp>
#include <stdexcept>

#include "depthai/device/Device.hpp"
#include "depthai/device/Platform.hpp"
#include "depthai/pipeline/InputQueue.hpp"
#include "depthai/pipeline/Pipeline.hpp"
#include "depthai/pipeline/node/internal/XLinkOut.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Telemetry.hpp"
#include "utility/WorldConstraintsUtils.hpp"

namespace dai {
namespace node {

namespace {

void addAutoCalibrationAggregateRotationDifference(
    nlohmann::json& properties, const std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::array<double, 3>>& pairwiseRotationDifferenceSums) {
    auto pairwiseRotationDifferenceJson = nlohmann::json::array();
    for(const auto& [socketPair, rotationSum] : pairwiseRotationDifferenceSums) {
        pairwiseRotationDifferenceJson.push_back({{"socket_a", dai::toString(socketPair.first)},
                                                  {"socket_b", dai::toString(socketPair.second)},
                                                  {"rotation_difference_sum", {rotationSum[0], rotationSum[1], rotationSum[2]}}});
    }
    properties["auto_calibration_pairwise_rotation_difference_sums"] = std::move(pairwiseRotationDifferenceJson);
}

}  // namespace

struct AutoCalibration::TelemetryAggregateState {
    std::mutex mutex;
    std::uint64_t cyclesCompleted = 0;
    std::uint64_t recalibrationTriggered = 0;
    std::uint64_t recalibrationSucceeded = 0;
    std::uint64_t recalibrationFailed = 0;
    std::uint64_t calibrationUpdated = 0;
    std::uint64_t outputSent = 0;
    double cycleDurationSum = 0.0;
    double recalibrationDurationSum = 0.0;
    double latestCycleDuration = 0.0;
    double dataConfidenceSum = 0.0;
    std::uint64_t dataConfidenceSamples = 0;
    double calibrationConfidenceSum = 0.0;
    std::uint64_t calibrationConfidenceSamples = 0;
    std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::array<double, 3>> pairwiseRotationDifferenceSums;
};

const char* telemetryAutoCalibrationModeName(const AutoCalibrationConfig::Mode mode) {
    switch(mode) {
        case AutoCalibrationConfig::Mode::ON_START:
            return "ON_START";
        case AutoCalibrationConfig::Mode::CONTINUOUS:
            return "CONTINUOUS";
    }
    return "UNKNOWN";
}

constexpr int MAX_FAILS_PER_RECALIBRATION_DEFAULT = 5;
constexpr double RADIANS_PER_DEGREE = 3.14159265358979323846 / 180.0;
constexpr double MIN_CONFIDENCE_GAIN = 0.05;
constexpr std::array<double, 3> NEGLIGIBLE_CHANGE_PX = {0.5, 0.1, 0.5};  // Pitch, yaw, roll at a width of 1280
constexpr int GATE_FPS_DEFAULT = 5;
constexpr int BYTES_PER_SECOND_LIMIT_DEFAULT = GATE_FPS_DEFAULT * 1280 * 800 * 2;
constexpr int PACKET_SIZE_DEFAULT = 100000;

bool areLensesWide(const CalibrationHandler& handler) {
    auto eepromData = handler.getEepromData();
    const auto& hardwareConf = eepromData.hardwareConf;
    size_t start = 0;

    while(start < hardwareConf.size()) {
        const size_t end = hardwareConf.find('-', start);
        const std::string token = hardwareConf.substr(start, end == std::string::npos ? std::string::npos : end - start);

        if(token == "FV01" || token == "FV05") {
            return true;
        }
        if(token.rfind("FV", 0) == 0) {
            return false;
        }

        if(end == std::string::npos) break;
        start = end + 1;
    }
    return false;
}

bool isNegligibleChange(const std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::vector<float>>& rotationDifference,
                        const CalibrationHandler& handler) {
    if(rotationDifference.empty()) return false;
    for(const auto& [sockets, degrees] : rotationDifference) {
        const float focalLength = handler.getCameraIntrinsics(sockets.first, 1280, 800)[0][0];
        for(std::size_t axis = 0; axis < NEGLIGIBLE_CHANGE_PX.size(); ++axis) {
            if(!(degrees.at(axis) * RADIANS_PER_DEGREE * focalLength < NEGLIGIBLE_CHANGE_PX[axis])) return false;
        }
    }
    return true;
}

void AutoCalibration::logReport(const Report& report, unsigned int iteration) const {
    logger->info("====== AutoCalibration iteration {} / {} ========", iteration, initialConfig->maxIterations);
    logger->info("Iteration time:         {:.2f}s", report.elapsedSeconds);
    logger->info("dataConfidence          {:.4f}     {:.2f}", report.dataConfidence, initialConfig->dataConfidenceThreshold);
    logger->info("calibrationConfidence   {:.4f}     {:.2f}", report.calibrationConfidence, initialConfig->calibrationConfidenceThreshold);

    if(report.calibrationUpdated) {
        logger->info("Calibration successfully updated");
        logger->info("=================================================");
        return;
    }

    if(report.recalibrating) {
        logger->info("recalibration  {}", report.recalibrationPassed ? "Passed" : "Failed");
        if(report.recalibrationPassed) {
            logger->info("    Recalibration time:   {:.2f}s", report.elapsedRecalibrationSeconds);
            logger->info("    number of iterations  {}", report.numIterationPerRecalibration);
            for(const auto& [socketPair, rotationDifference] : report.pairwiseRotationDifference) {
                if(rotationDifference.size() < 3) continue;
                logger->info("    pairwise rotation difference {} -> {}   {:.4f}  {:.4f}  {:.4f}",
                             toString(socketPair.first),
                             toString(socketPair.second),
                             rotationDifference[0],
                             rotationDifference[1],
                             rotationDifference[2]);
            }
            logger->info("    dataQuality           {:.4f}", report.dataQualityAfterRecalibration);
        }
        unsigned i = 0;
        for(const auto& coverageData : report.coveragesAcquired) {
            logger->info("    recalibration iteration:");
            logger->info("        {}    coverageAcquired    {:.1f}    dataAcquired    {:.1f}", i + 1, coverageData.first, coverageData.second);
            i += 1;
        }
    } else {
        logger->info("Recalibration  not triggered");
    }
    logger->info("=================================================");
}

void AutoCalibration::logConfig() const {
    logger->info("====== AutoCalibration Configuration ======");
    logger->info("Mode:                   {}", initialConfig->mode == AutoCalibrationConfig::CONTINUOUS ? "CONTINUOUS" : "ON_START");
    logger->info("Sleeping Time:          {}s", initialConfig->sleepingTime);
    logger->info("Calib. Confidence Thr:  {:.2f}", initialConfig->calibrationConfidenceThreshold);
    logger->info("Data Confidence Thr:    {:.2f}", initialConfig->dataConfidenceThreshold);
    logger->info("Max Iterations:         {}", initialConfig->maxIterations);
    logger->info("Max Images/Recalib:     {}", initialConfig->maxImagesPerRecalibration);
    logger->info("Validation Set Size:    {}", initialConfig->validationSetSize);
    logger->info("Flash Calibration:      {}", initialConfig->flashCalibration ? "Yes" : "No");
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4  // On the device, DynamicCalibration logs its own constraints
    if(const auto constraints = dynamicCalibration->getWorldConstraints()) {
        logger->info("Marker Constraints:     {} markers, {} marker distances, {} socket distances ({})",
                     utility::referencedMarkerIds(*constraints).size(),
                     constraints->markerDistances.size(),
                     constraints->socketDistances.size(),
                     constraints->markerType == MarkerType::ARUCO ? toString(constraints->arucoDictionary) : toString(constraints->markerType));
    } else {
        logger->info("Marker Constraints:     none");
    }
#endif
    logger->info("===========================================");
}

AutoCalibration::~AutoCalibration() {
    if(telemetryAggregateMetricsHandle != 0) {
        utility::Telemetry::getInstance().removeAggregateMetrics(telemetryAggregateMetricsHandle);
        telemetryAggregateMetricsHandle = 0;
    }
}

AutoCalibration::Properties& AutoCalibration::getProperties() {
    if(!runOnHost()) {
        properties.initialConfig = *initialConfig;  // A device node starts from this serialized copy
        properties.hasWorldConstraints = hasWorldConstraints();
    }
    return properties;
}

void AutoCalibration::appendTelemetryAggregateProperties(nlohmann::json& properties, const TelemetryAggregateState& telemetryAggregateState) {
    properties["auto_calibration_cycles_completed"] = telemetryAggregateState.cyclesCompleted;
    properties["auto_calibration_recalibration_triggered"] = telemetryAggregateState.recalibrationTriggered;
    properties["auto_calibration_recalibration_succeeded"] = telemetryAggregateState.recalibrationSucceeded;
    properties["auto_calibration_recalibration_failed"] = telemetryAggregateState.recalibrationFailed;
    properties["auto_calibration_calibration_updated"] = telemetryAggregateState.calibrationUpdated;
    properties["auto_calibration_output_sent"] = telemetryAggregateState.outputSent;
    properties["auto_calibration_cycle_duration_latest_s"] = telemetryAggregateState.latestCycleDuration;
    properties["auto_calibration_cycle_duration_avg_s"] =
        telemetryAggregateState.cyclesCompleted == 0 ? 0.0 : telemetryAggregateState.cycleDurationSum / telemetryAggregateState.cyclesCompleted;
    const auto recalibrationCount = telemetryAggregateState.recalibrationSucceeded + telemetryAggregateState.recalibrationFailed;
    properties["auto_calibration_recalibration_duration_avg_s"] =
        recalibrationCount == 0 ? 0.0 : telemetryAggregateState.recalibrationDurationSum / static_cast<double>(recalibrationCount);
    properties["auto_calibration_avg_data_confidence"] =
        telemetryAggregateState.dataConfidenceSamples == 0
            ? 0.0
            : telemetryAggregateState.dataConfidenceSum / static_cast<double>(telemetryAggregateState.dataConfidenceSamples);
    properties["auto_calibration_avg_calibration_confidence"] =
        telemetryAggregateState.calibrationConfidenceSamples == 0
            ? 0.0
            : telemetryAggregateState.calibrationConfidenceSum / static_cast<double>(telemetryAggregateState.calibrationConfidenceSamples);
    addAutoCalibrationAggregateRotationDifference(properties, telemetryAggregateState.pairwiseRotationDifferenceSums);
}

void AutoCalibration::recordAggregateCycle(double elapsedSeconds) {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    telemetryAggregateState->cyclesCompleted += 1;
    telemetryAggregateState->cycleDurationSum += elapsedSeconds;
    telemetryAggregateState->latestCycleDuration = elapsedSeconds;
}

void AutoCalibration::recordAggregateRecalibrationTriggered() {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    telemetryAggregateState->recalibrationTriggered += 1;
}

void AutoCalibration::recordAggregateOutput(bool calibrationUpdated) {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    if(calibrationUpdated) {
        telemetryAggregateState->calibrationUpdated += 1;
    }
    telemetryAggregateState->outputSent += 1;
}

void AutoCalibration::recordAggregateRecalibration(bool passed, double elapsedSeconds) {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    if(passed) {
        telemetryAggregateState->recalibrationSucceeded += 1;
    } else {
        telemetryAggregateState->recalibrationFailed += 1;
    }
    telemetryAggregateState->recalibrationDurationSum += elapsedSeconds;
}

void AutoCalibration::recordAggregateValidationMetrics(double dataConfidence, double calibrationConfidence) {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    telemetryAggregateState->dataConfidenceSum += dataConfidence;
    telemetryAggregateState->dataConfidenceSamples += 1;
    telemetryAggregateState->calibrationConfidenceSum += calibrationConfidence;
    telemetryAggregateState->calibrationConfidenceSamples += 1;
}

void AutoCalibration::recordAggregateRotationDifference(
    const std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, std::vector<float>>& pairwiseRotationDifference) {
    if(!telemetryAggregateState) {
        return;
    }

    std::lock_guard<std::mutex> lock(telemetryAggregateState->mutex);
    for(const auto& [socketPair, rotationDifference] : pairwiseRotationDifference) {
        auto& rotationSum = telemetryAggregateState->pairwiseRotationDifferenceSums[socketPair];
        const auto copyCount = std::min<std::size_t>(3, rotationDifference.size());
        for(std::size_t axis = 0; axis < copyCount; ++axis) {
            rotationSum[axis] += static_cast<double>(rotationDifference[axis]);
        }
    }
}

void AutoCalibration::setRunOnHost(bool runOnHost) {  // The calibration library ships only in the RVC4 firmware
    DAI_CHECK_V(runOnHost || !device || device->getPlatform() == Platform::RVC4, "AutoCalibration: running on device is supported only on RVC4");
    runOnHostVar = runOnHost;
    dynamicCalibration->setRunOnHost(runOnHost);  // Else the gated frames still cross the link
}

void AutoCalibration::setThreadPolicy(const DynamicCalibrationThreadPolicy& policy) {
    dynamicCalibration->setThreadPolicy(policy);
}

DynamicCalibrationThreadPolicy AutoCalibration::getThreadPolicy() const {
    return dynamicCalibration->getThreadPolicy();
}

CalibrationHandler AutoCalibration::readCurrentCalibration() {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    return getParentPipeline().getCalibrationData();  // Not cached: DynamicCalibration or setCalibration() can replace it
#else
    return device->getCalibration();
#endif
}

bool AutoCalibration::hasWorldConstraints() const {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    return properties.hasWorldConstraints;
#else
    return getWorldConstraints().has_value();
#endif
}

int AutoCalibration::gateFps() const {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    return GATE_FPS_DEFAULT;  // No gate subnode in the firmware; build() sets the host gate to this rate
#else
    return gate->initialConfig->fps;
#endif
}

void addPoolsForAutoCalibration(const std::shared_ptr<Camera>& camera, int additionalPools) {
    auto numIspPool = camera->getIspNumFramesPool();
    if(numIspPool > 0) {
        camera->setIspNumFramesPool(numIspPool + additionalPools);
    } else {
        camera->setIspNumFramesPool(6);  // 6 is a known-safe baseline pool size
    }
}

std::shared_ptr<AutoCalibration> AutoCalibration::build(const std::shared_ptr<Camera>& cameraLeft, const std::shared_ptr<Camera>& cameraRight) {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    (void)cameraLeft;
    (void)cameraRight;
    throw std::runtime_error("AutoCalibration::build is only available on the host");
#else
    if(!cameraLeft || !cameraRight) {
        throw std::invalid_argument("AutoCalibration::build requires non-null camera pointers");
    }

    sync->setRunOnHost(false);
    gate->setRunOnHost(false);
    auto outputCameraLeft = cameraLeft->requestIspOutput();
    auto outputCameraRight = cameraRight->requestIspOutput();
    outputCameraLeft->link(left);
    outputCameraRight->link(right);
    sync->out.link(gate->input);
    gate->output.link(dynamicCalibration->syncInput);
    if(device->getPlatform() == Platform::RVC2) {
        addPoolsForAutoCalibration(cameraLeft, 3);
        addPoolsForAutoCalibration(cameraRight, 3);
    }

    dynamicCalibrationCommandQueue.link(dynamicCalibration->inputControl);
    gateControlQueue.link(gate->inputControl);

    dynamicCalibration->calibrationOutput.link(dynamicCalibrationQueue);
    dynamicCalibration->coverageOutput.link(coverageQueue);
    dynamicCalibration->metricsOutput.link(metricsQueue);
    gate->output.link(gateOutput);

    gate->initialConfig->open = false;
    gate->initialConfig->fps = GATE_FPS_DEFAULT;
    left.setMaxSize(1);  // Sync holds frames from one camera while it waits for the other; keep it from draining that camera's ISP pool
    right.setMaxSize(1);
    dynamicCalibration->syncInput.setMaxSize(1);
    return std::static_pointer_cast<AutoCalibration>(shared_from_this());
#endif
}

bool AutoCalibration::runOnHost() const {
    return runOnHostVar;
}

void AutoCalibration::postBuildStage() {
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if(!runOnHost()) {  // On the device, gated frames never cross the link
        return;
    }
    auto xlinkBridge = gate->output.getXLinkBridge();
    if(!xlinkBridge || !xlinkBridge->xLinkOut) {
        logger->warn("AutoCalibration: missing XLink bridge; skipping output throttling setup.");
        return;
    }
    xlinkBridge->xLinkOut->setBytesPerSecondLimit(BYTES_PER_SECOND_LIMIT_DEFAULT);
    xlinkBridge->xLinkOut->setPacketSize(PACKET_SIZE_DEFAULT);
    xlinkBridge->xLinkOut->input.setMaxSize(1);
    xlinkBridge->xLinkOut->input.setBlocking(false);
#endif
}

void AutoCalibration::discardQueuedFrames() {  // In the firmware the next ResetData drops them, so one frame can carry over after loadData()
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    dynamicCalibration->syncInput.tryGetAll<dai::MessageGroup>();
#endif
}

void AutoCalibration::loadData(unsigned int numImages) {
    gateControlQueue.send(dai::GateControl::openGate(-1, gateFps()));
    coverageQueue.tryGetAll<dai::CoverageData>();
    for(unsigned int i = 0; i < numImages; i++) {
        dynamicCalibrationCommandQueue.send(DCC::loadImage());
        coverageQueue.get<dai::CoverageData>();  // wait until the data are loaded
    }
    gateControlQueue.send(dai::GateControl::closeGate());
    discardQueuedFrames();
}

std::shared_ptr<dai::CalibrationMetrics> AutoCalibration::getMetrics(const std::shared_ptr<dai::CalibrationHandler>& calibration) {
    dynamicCalibrationCommandQueue.send(DCC::computeCalibrationMetrics(*calibration));
    return metricsQueue.get<dai::CalibrationMetrics>();
}

void AutoCalibration::buildInternal() {
    setUp();
}

void AutoCalibration::setUp() {
    logger = pimpl->logger;
    telemetryAggregateState = std::make_shared<TelemetryAggregateState>();
    auto telemetryState = telemetryAggregateState;
    telemetryAggregateMetricsHandle = utility::Telemetry::getInstance().addAggregateMetrics([telemetryState](nlohmann::json& properties) {
        std::lock_guard<std::mutex> lock(telemetryState->mutex);
        appendTelemetryAggregateProperties(properties, *telemetryState);
    });
#ifndef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    if(!device) {
        return;
    }
#endif
    if(initialConfig->dataConfidenceThreshold < 0.0) {
        initialConfig->dataConfidenceThreshold = areLensesWide(readCurrentCalibration()) ? 0.65 : 0.85;
    }
}

void AutoCalibration::setWorldConstraints(const WorldConstraints& constraints) {
    dynamicCalibration->setWorldConstraints(constraints);
}

void AutoCalibration::setWorldConstraintsFromJson(const std::string& json) {
    dynamicCalibration->setWorldConstraintsFromJson(json);
}

void AutoCalibration::setWorldConstraintsFromFile(const std::filesystem::path& path) {
    dynamicCalibration->setWorldConstraintsFromFile(path);
}

void AutoCalibration::clearWorldConstraints() {
    dynamicCalibration->clearWorldConstraints();
}

std::optional<WorldConstraints> AutoCalibration::getWorldConstraints() const {
    return dynamicCalibration->getWorldConstraints();
}

std::shared_ptr<dai::CalibrationHandler> AutoCalibration::getNewCalibration(unsigned int maxNumIteration, Report& report) {
    auto startTime = std::chrono::steady_clock::now();                   // Start timer
    dynamicCalibrationQueue.tryGetAll<dai::DynamicCalibrationResult>();  // Drain: validation consumes only coverage, so stale results can stay queued
    coverageQueue.tryGetAll<dai::CoverageData>();
    gateControlQueue.send(dai::GateControl::openGate(-1, gateFps()));
    recordAggregateRecalibrationTriggered();
    std::shared_ptr<CoverageData> coverage;
    for(unsigned int i = 0; i < maxNumIteration; i++) {
        logger->info("=== AutoCalibration: START recalib {}/{}", i + 1, maxNumIteration);
        dynamicCalibrationCommandQueue.send(DCC::startCalibration(0.5f, 5.0f, true, true));
        for(unsigned int numLoadedImages = 0; numLoadedImages < initialConfig->maxImagesPerRecalibration; numLoadedImages++) {
            if(!mainLoop()) return nullptr;
            auto dynCalibrationResult = dynamicCalibrationQueue.get<dai::DynamicCalibrationResult>();
            coverage = coverageQueue.get<dai::CoverageData>();
            logger->debug("=== AutoCalibration: MID recalib {}/{} img {}/{} noData info=\"{}\" cov={:.2f} data={:.2f} ===",
                          i + 1,
                          maxNumIteration,
                          numLoadedImages + 1,
                          initialConfig->maxImagesPerRecalibration,
                          dynCalibrationResult->info,
                          coverage ? coverage->coverageAcquired : 0.0f,
                          coverage ? coverage->dataAcquired : 0.0f);
            if(dynCalibrationResult->calibrationData) {
                if(dynCalibrationResult->calibrationData.value().dataConfidence > initialConfig->dataConfidenceThreshold) {
                    gateControlQueue.send(dai::GateControl::closeGate());
                    discardQueuedFrames();
                    dynamicCalibrationCommandQueue.send(DCC::resetData());
                    report.numIterationPerRecalibration = i + 1;
                    report.numImagesLoadedForSuccessfulRecalibration = numLoadedImages + 1;
                    report.dataQualityAfterRecalibration = dynCalibrationResult->calibrationData.value().dataConfidence;
                    report.recalibrationPassed = true;
                    report.pairwiseRotationDifference = dynCalibrationResult->calibrationData.value().calibrationDifference.pairwiseRotationDifference;
                    auto endTime = std::chrono::steady_clock::now();
                    std::chrono::duration<double> elapsed = endTime - startTime;
                    report.elapsedRecalibrationSeconds = elapsed.count();
                    report.coveragesAcquired.push_back({coverage->coverageAcquired, coverage->dataAcquired});
                    recordAggregateRecalibration(true, report.elapsedRecalibrationSeconds);
                    recordAggregateRotationDifference(report.pairwiseRotationDifference);
                    return std::make_shared<dai::CalibrationHandler>(dynCalibrationResult->calibrationData.value().newCalibration);
                }
                dynamicCalibrationCommandQueue.send(DCC::resetData());
                break;
            }
        }

        if(coverage) {
            report.coveragesAcquired.push_back({coverage->coverageAcquired, coverage->dataAcquired});
        } else {
            report.coveragesAcquired.push_back({0., 0.});
        }
    }
    dynamicCalibrationCommandQueue.send(DCC::stopCalibration());
    report.recalibrationPassed = false;
    report.numIterationPerRecalibration = maxNumIteration;
    gateControlQueue.send(dai::GateControl::closeGate());
    discardQueuedFrames();
    auto endTime = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed = endTime - startTime;
    report.elapsedRecalibrationSeconds = elapsed.count();
    recordAggregateRecalibration(false, report.elapsedRecalibrationSeconds);
    return nullptr;
}

bool AutoCalibration::updateCalibrationProcess(std::shared_ptr<dai::CalibrationHandler> calibration) {
    if(initialConfig->validationSetSize < 0) {
        throw std::invalid_argument("AutoCalibration: validationSetSize must be non-negative");
    }

    const auto currentCalibration = calibration;
    unsigned int numIterations = 0;
    while(numIterations < initialConfig->maxIterations && mainLoop()) {
        auto startTime = std::chrono::steady_clock::now();  // Start timer
        logger->info("=== AutoCalibration: update iteration {}/{} (validationSetSize={}) ---",
                     numIterations + 1,
                     initialConfig->maxIterations,
                     initialConfig->validationSetSize);
        Report report;
        dynamicCalibrationCommandQueue.send(DCC::resetData());
        if(initialConfig->validationSetSize == 0) {
            auto newCalibration = getNewCalibration(MAX_FAILS_PER_RECALIBRATION_DEFAULT, report);
            if(newCalibration) {
                dynamicCalibrationCommandQueue.send(DCC::applyCalibration(*newCalibration, initialConfig->flashCalibration));
                auto resultOutput = std::make_shared<AutoCalibrationResult>(0., 0., true, *newCalibration);
                output.send(resultOutput);
                recordAggregateOutput(true);
                report.calibrationUpdated = true;
                auto endTime = std::chrono::steady_clock::now();
                std::chrono::duration<double> elapsed = endTime - startTime;
                report.elapsedSeconds = elapsed.count();  // Set duration
                logReport(report, numIterations + 1);
                return true;
            }
        } else {
            logger->info("=== AutoCalibration: loading validation data ({}) ---", initialConfig->validationSetSize);
            loadData(static_cast<unsigned int>(initialConfig->validationSetSize));
            auto metrics = getMetrics(calibration);
            report.dataConfidence = metrics->dataConfidence;
            report.calibrationConfidence = metrics->calibrationConfidence;
            recordAggregateValidationMetrics(report.dataConfidence, report.calibrationConfidence);
            if(metrics->dataConfidence > initialConfig->dataConfidenceThreshold) {
                const bool hasToBeatCurrent = calibration != currentCalibration && !hasWorldConstraints();  // The score cannot see a yaw corrected by markers
                const double requiredConfidence = hasToBeatCurrent  // Fitted to this scene, a wrong calibration scores high as well
                                                      ? getMetrics(currentCalibration)->calibrationConfidence + MIN_CONFIDENCE_GAIN
                                                      : initialConfig->calibrationConfidenceThreshold;
                if(metrics->calibrationConfidence > requiredConfidence) {
                    dynamicCalibrationCommandQueue.send(DCC::applyCalibration(*calibration, initialConfig->flashCalibration));
                    if(mainLoop()) dynamicCalibrationCommandQueue.send(DCC::resetData());  // Free the images: the next update comes after a sleep, or never
                    auto resultOutput = std::make_shared<AutoCalibrationResult>(metrics->dataConfidence, metrics->calibrationConfidence, true, *calibration);
                    output.send(resultOutput);
                    recordAggregateOutput(true);
                    report.calibrationUpdated = true;
                    auto endTime = std::chrono::steady_clock::now();
                    std::chrono::duration<double> elapsed = endTime - startTime;
                    report.elapsedSeconds = elapsed.count();  // Set duration
                    logReport(report, numIterations + 1);
                    return true;
                }
                auto newCalibration = getNewCalibration(MAX_FAILS_PER_RECALIBRATION_DEFAULT, report);
                report.recalibrating = true;
                if(newCalibration) {
                    if(isNegligibleChange(report.pairwiseRotationDifference, *currentCalibration)) {
                        logger->info("Recalibration found only a negligible change, keeping the current calibration");
                        output.send(
                            std::make_shared<AutoCalibrationResult>(metrics->dataConfidence, metrics->calibrationConfidence, true, *currentCalibration));
                        recordAggregateOutput(false);
                        const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - startTime;
                        report.elapsedSeconds = elapsed.count();
                        logReport(report, numIterations + 1);
                        return true;
                    }
                    calibration = std::move(newCalibration);
                }
            }
        }
        auto endTime = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = endTime - startTime;
        report.elapsedSeconds = elapsed.count();  // Set duration
        logReport(report, numIterations + 1);
        ++numIterations;
    }

    if(mainLoop() && calibration) {
        dynamicCalibrationCommandQueue.send(DCC::resetData());
        auto resultOutput = std::make_shared<AutoCalibrationResult>(0., 0., false, *calibration);
        output.send(resultOutput);
        recordAggregateOutput(false);
    }
    return false;
}

void AutoCalibration::runContinuousMode() {
    while(mainLoop()) {
        auto startTime = std::chrono::steady_clock::now();
        const auto passed = updateCalibrationProcess(std::make_shared<dai::CalibrationHandler>(readCurrentCalibration()));
        auto endTime = std::chrono::steady_clock::now();
        std::chrono::duration<double> elapsed = endTime - startTime;
        recordAggregateCycle(elapsed.count());
        utility::Telemetry::getInstance().event(
            "depthai_auto_calibration_run_finished",
            nlohmann::json{{"mode", telemetryAutoCalibrationModeName(initialConfig->mode)}, {"passed", passed}, {"elapsed_seconds", elapsed.count()}});
        logger->info("AutoCalibration update took: {:.2f}s", elapsed.count());
        int elapsedSleeping = 0;
        while(elapsedSleeping < initialConfig->sleepingTime && mainLoop()) {
            std::this_thread::sleep_for(std::chrono::seconds(1));
            elapsedSleeping += 1;
        }
    }
}

void AutoCalibration::runOnStartMode(std::shared_ptr<dai::CalibrationHandler> calibration) {
    auto startTime = std::chrono::steady_clock::now();
    const auto passed = updateCalibrationProcess(std::move(calibration));
    auto endTime = std::chrono::steady_clock::now();
    std::chrono::duration<double> elapsed = endTime - startTime;
    recordAggregateCycle(elapsed.count());
    utility::Telemetry::getInstance().event(
        "depthai_auto_calibration_run_finished",
        nlohmann::json{{"mode", telemetryAutoCalibrationModeName(initialConfig->mode)}, {"passed", passed}, {"elapsed_seconds", elapsed.count()}});
    logger->info("AutoCalibration update took: {:.2f}s", elapsed.count());
}

bool AutoCalibration::validateIncomingData() {
    std::chrono::seconds waitingTime(1);
    bool timedout = true;

    while(mainLoop()) {
        gateControlQueue.send(dai::GateControl::openGate(1, gateFps()));
        auto messageGroup = gateOutput.get<MessageGroup>(waitingTime, timedout);

        if(!timedout && messageGroup) {
            auto leftImgFrame = messageGroup->get<ImgFrame>(leftInputName);
            auto rightImgFrame = messageGroup->get<ImgFrame>(rightInputName);

            if(!leftImgFrame || !rightImgFrame) {
                logger->warn("AutoCalibration: Not initialized - Empty message groups.");
                return false;
            }

            if(leftImgFrame->getWidth() != rightImgFrame->getWidth() || leftImgFrame->getHeight() != rightImgFrame->getHeight()) {
                logger->info("AutoCalibration: Not initialized - currently supports only sensors with same resolutions.");
                return false;
            }
            const auto h = leftImgFrame->getHeight();
            const auto w = leftImgFrame->getWidth();

            const bool supportedResolution = (h == 800 && w == 1280) || (h == 400 && w == 640);

            if(!supportedResolution) {
                logger->info(
                    "AutoCalibration: Not initialized - currently supports only "
                    "1280x800 or 640x400 resolution not {}x{}.",
                    w,
                    h);
                return false;
            }
            return true;
        }
    }
    return false;
}

void AutoCalibration::run() {
#ifdef DEPTHAI_INTERNAL_DEVICE_BUILD_RVC4
    setUp();  // The firmware constructs the node without buildInternal()
    logger->info("{} running on device.", this->getName());
#else
    logger->info("{} running on {}.", this->getName(), runOnHostVar ? "host" : "device");
#endif
    logger->info("AutoCalibration started to work!");
    if(!validateIncomingData()) {
        return;
    }
    utility::Telemetry::getInstance().event("depthai_auto_calibration_node_started",
                                            nlohmann::json{{"mode", telemetryAutoCalibrationModeName(initialConfig->mode)},
                                                           {"sleeping_time_s", initialConfig->sleepingTime},
                                                           {"max_iterations", initialConfig->maxIterations},
                                                           {"max_images_per_recalibration", initialConfig->maxImagesPerRecalibration},
                                                           {"validation_set_size", initialConfig->validationSetSize},
                                                           {"data_confidence_threshold", initialConfig->dataConfidenceThreshold},
                                                           {"calibration_confidence_threshold", initialConfig->calibrationConfidenceThreshold},
                                                           {"flash_calibration", initialConfig->flashCalibration}});
    logConfig();
    switch(initialConfig->mode) {
        case AutoCalibrationConfig::Mode::CONTINUOUS:
            logger->info("Running continuous mode.");
            runContinuousMode();
            break;
        case AutoCalibrationConfig::Mode::ON_START:
            logger->info("Running on-start mode.");
            runOnStartMode(std::make_shared<dai::CalibrationHandler>(readCurrentCalibration()));
            logger->info("On-start mode finished.");
            break;
        default:
            logger->info("Incorrect AutoCalibration mode.");
            break;
    }
}

}  // namespace node
}  // namespace dai
