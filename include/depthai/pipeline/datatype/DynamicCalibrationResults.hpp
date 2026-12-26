#pragma once

#include <depthai/common/ProcessorType.hpp>
#include <depthai/common/optional.hpp>
#include <map>
#include <unordered_map>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

using RotationChangePerAxis = std::vector<float>;

/**
 * @defgroup dcl_results Dynamic Calibration Messages
 * @brief Result messages produced by the Dynamic Calibration Library (DCL).
 * @{
 */

/**
 * @brief Coverage information for a single frame.
 *
 * Contains 2D spatial coverage metrics used internally during
 * dynamic calibration to measure how well the image area has been populated.
 *
 * @ingroup dcl_results
 */
struct CoverageData : public Buffer {
    CoverageData() = default;
    virtual ~CoverageData();

    /**
     * @brief Serialize CoverageData to buffer.
     */
    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::CoverageData;
    }

    /** @name Spatial coverage matrices */
    ///@{

    /** @deprecated Use coveragePerCell keyed by CameraBoardSocket instead. */
    std::vector<std::vector<float>> coveragePerCellA;

    /** @deprecated Use coveragePerCell keyed by CameraBoardSocket instead. */
    std::vector<std::vector<float>> coveragePerCellB;

    /** 2D coverage matrix for each connected input, keyed by camera socket. Values are ∈ [0, 1]. */
    std::unordered_map<CameraBoardSocket, std::vector<std::vector<float>>> coveragePerCell;

    ///@}

    /** @name Summary coverage metrics */
    ///@{

    /** Overall mean coverage across both inputs ∈ [0, 1]. */
    float meanCoverage = 0.0f;

    /** Proportion of desired spatial coverage acquired so far. */
    float coverageAcquired = 0.0f;

    /** Proportion of calibration-relevant data acquired from the frame. */
    float dataAcquired = 0.0f;

    ///@}

    /**
     * @brief Marker status of one frame set when world constraints are configured.
     *
     * A frame set is accepted for the calibration only when every marker the constraints refer to is seen by at
     * least two of the calibrated cameras, at or above the minimum marker size. Rejected sets are not loaded.
     */
    struct MarkerCoverage {
        MarkerCoverage() {}  // Not defaulted: GCC 9 of the RVC2 firmware could not use it in std::optional

        /** Marker ids any distance or size of the constraints refers to, sorted. */
        std::vector<int32_t> requiredMarkers;
        /** Cameras that saw each marker in this frame set, large enough to be used. */
        std::map<int32_t, std::vector<CameraBoardSocket>> seenBy;
        /** Required markers not seen by two cameras in this frame set. Empty when the set was accepted. */
        std::vector<int32_t> missingMarkers;
        /** Required markers that were seen but below the minimum size, with the largest size seen in pixels. */
        std::map<int32_t, float> tooSmallPx;
        /** Required markers seen by two cameras in this frame set, divided by the number of required markers ∈ [0, 1]. */
        float markersAcquired = 0.0f;
        /** True when this frame set was loaded into the calibration. */
        bool accepted = false;
        /** Frame sets with marker observations kept for the calibration so far, oldest dropped at 50. */
        uint32_t observationSets = 0;
        DEPTHAI_SERIALIZE_DECL(MarkerCoverage, requiredMarkers, seenBy, missingMarkers, tooSmallPx, markersAcquired, accepted, observationSets);
    };
    /** Marker status of the frame set this message belongs to; set only when world constraints are configured. */
    std::optional<MarkerCoverage> markers;

    DEPTHAI_SERIALIZE_DECL(CoverageData, coveragePerCellA, coveragePerCellB, coveragePerCell, meanCoverage, dataAcquired, coverageAcquired, markers);
};

/**
 * @brief Summary of calibration quality metrics.
 *
 * Returned from a calibration quality check. Describes
 * expected accuracy improvement if a new calibration were applied.
 *
 * @ingroup dcl_results
 */
struct CalibrationQuality : public Buffer {
    /**
     * @brief Quality metrics describing differences between current
     *        and predicted calibration.
     *
     * @ingroup dcl_results
     */
    struct Data {
        Data() {}  // Not defaulted: GCC 9 of the RVC2 firmware could not use it in std::optional

        /** @deprecated Rotation difference between old and new extrinsics (degrees). */
        std::array<float, 3> rotationChange{};

        /**
         * @deprecated
         * Predicted relative depth error difference between current and new calibration.
         * Reported at reference distances [1m, 2m, 5m, 10m].
         * Units: percent [%].
         */
        std::vector<double> depthErrorDifference;

        /** Sampson error of currently installed calibration. */
        float sampsonErrorCurrent = 0.0f;

        /** Estimated new Sampson error if the new calibration is applied. */
        float sampsonErrorNew = 0.0f;

        /** Pairwise per-axis rotation deltas keyed by camera socket pairs. */
        std::map<std::pair<CameraBoardSocket, CameraBoardSocket>, RotationChangePerAxis> pairwiseRotationDifference;

        DEPTHAI_SERIALIZE_DECL(Data, rotationChange, sampsonErrorCurrent, sampsonErrorNew, depthErrorDifference, pairwiseRotationDifference);
    };

    CalibrationQuality() = default;
    virtual ~CalibrationQuality();

    /**
     * @brief Construct a CalibrationQuality message with data.
     * @param qualityData Metrics describing the quality difference.
     * @param info Informational text describing the result.
     */
    CalibrationQuality(Data qualityData, std::string info) : qualityData(std::make_optional(std::move(qualityData))), info(std::move(info)) {}

    /**
     * @brief Construct a CalibrationQuality message without metric data.
     * @param info Informational text describing the result.
     */
    CalibrationQuality(std::string info) : qualityData(std::nullopt), info(std::move(info)) {}

    /** Optional quality metrics. */
    std::optional<Data> qualityData;

    /** Human-readable result description. */
    std::string info;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::CalibrationQuality;
    }

    DEPTHAI_SERIALIZE_DECL(CalibrationQuality, qualityData, info);
};

/**
 * @brief Final result of running dynamic calibration.
 *
 * Includes metrics evaluating the reliability of the calibration
 * and the quality of the data used to compute it.
 *
 * @ingroup dcl_results
 */
struct CalibrationMetrics : public Buffer {
    CalibrationMetrics() : calibrationConfidence(0.0), dataConfidence(0.0) {}
    virtual ~CalibrationMetrics();

    /** * @brief Confidence score of the computed calibration.
     * * A normalized value between 0.0 and 1.0 indicating how much you can
     * trust the resulting calibration.
     */
    double calibrationConfidence;

    /** * @brief Quality score of the input data.
     * * A normalized value between 0.0 and 1.0 indicating how much you can
     * trust the data.
     */
    double dataConfidence;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::CalibrationMetrics;
    }

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DEPTHAI_SERIALIZE_DECL(CalibrationMetrics, calibrationConfidence, dataConfidence);
};

/**
 * @brief Final result of running dynamic calibration.
 *
 * Includes:
 *  - newly computed calibration
 *  - previously installed calibration
 *  - metrics comparing the two
 *
 * @ingroup dcl_results
 */
struct DynamicCalibrationResult : public Buffer {
    /**
     * @brief Detailed calibration result.
     *
     * @ingroup dcl_results
     */
    struct Data {
        Data() {}  // Not defaulted: GCC 9 of the RVC2 firmware could not use it in std::optional

        /** Calibration produced by dynamic calibration. */
        dai::CalibrationHandler newCalibration;

        /** Calibration present before dynamic calibration. */
        dai::CalibrationHandler currentCalibration;

        /** Per-metric comparison of new vs old calibration. */
        CalibrationQuality::Data calibrationDifference;

        double dataConfidence = 0.0;

        DEPTHAI_SERIALIZE_DECL(Data, newCalibration, currentCalibration, calibrationDifference, dataConfidence);
    };

    DynamicCalibrationResult() = default;
    virtual ~DynamicCalibrationResult();

    /**
     * @brief Construct result including calibration data.
     */
    DynamicCalibrationResult(const Data& data, std::string information) : calibrationData(std::make_optional(data)), info(std::move(information)) {}

    /**
     * @brief Construct result containing only info text.
     */
    DynamicCalibrationResult(std::string information) : calibrationData(std::nullopt), info(std::move(information)) {}

    /** Optional calibration result data. */
    std::optional<Data> calibrationData;

    /** Informational result message. */
    std::string info;

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::DynamicCalibrationResult;
    }

    DEPTHAI_SERIALIZE_DECL(DynamicCalibrationResult, calibrationData, info);
};

/** @}  End of dcl_results group */

}  // namespace dai
