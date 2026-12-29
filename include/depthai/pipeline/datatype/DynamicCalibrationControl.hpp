#pragma once

#include <chrono>
#include <depthai/common/ProcessorType.hpp>
#include <depthai/common/optional.hpp>
#include <depthai/common/variant.hpp>
#include <depthai/pipeline/DeviceNode.hpp>
#include <nlohmann/json.hpp>
#include <string>
#include <unordered_map>
#include <variant>
#include <vector>

#include "depthai/device/CalibrationHandler.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"

namespace dai {

/**
 * @brief Control message used to manage Dynamic Calibration on the device.
 *
 * This class encapsulates all commands that can be sent to the DynamicCalibration node.
 * A command is represented using the @ref Command variant, which may contain one of the
 * command structures defined in the @ref Commands namespace.
 *
 * Factory methods (e.g., @ref calibrate, @ref startCalibration) allow convenient
 * creation of command objects.
 *
 * The message is serialized and transmitted to the device through an input queue.
 */
class DynamicCalibrationControl : public Buffer {
   public:
    /**
     * @brief Performance mode for Dynamic Calibration.
     *
     * These modes influence how aggressively calibration and quality checks
     * are performed on the device.
     */
    enum class PerformanceMode : int {
        DEFAULT = 0,               ///< Default behavior (balance quality and speed)
        STATIC_SCENERY = 1,        ///< Optimized for scenes with little or no motion
        OPTIMIZE_SPEED = 2,        ///< Favor faster processing at possible quality trade-off
        OPTIMIZE_PERFORMANCE = 3,  ///< Favor accuracy even at reduced speed
        SKIP_CHECKS = 4,           ///< Skip quality checks; force calibration actions
        RELAXED_COVERAGE = 5       ///< Allow lower coverage requirements before calibration actions
    };

    /**
     * @brief Namespace containing all command structures that may be used inside @ref Command.
     *
     * These structs represent individual commands that the Dynamic Calibration node
     * can execute. Each command corresponds to a specific action or configuration update.
     */
    struct Commands {
        /**
         * @brief Command to perform a full calibration run.
         */
        struct Calibrate {
            explicit Calibrate(bool force = false, bool keepCameraCenters = true) : force(force), keepCameraCenters(keepCameraCenters) {}
            bool force = false;             ///< Force calibration even when unnecessary.
            bool keepCameraCenters = true;  ///< Keep the position of the cameras.
            DEPTHAI_SERIALIZE_DECL(Calibrate, force, keepCameraCenters);
        };

        /**
         * @brief Command to compute calibration metrics (e.g., calibrationConfidence and dataConfidence).
         * * Evaluates the provided calibration data and computes relevant quality metrics.
         */
        struct ComputeCalibrationMetrics {
            ComputeCalibrationMetrics() = default;
            explicit ComputeCalibrationMetrics(dai::CalibrationHandler& calibration) : calibration(calibration) {}
            dai::CalibrationHandler calibration;
            DEPTHAI_SERIALIZE_DECL(ComputeCalibrationMetrics, calibration);
        };

        /**
         * @brief Command to perform a calibration quality check.
         */
        struct CalibrationQuality {
            explicit CalibrationQuality(bool force = false) : force(force) {}
            bool force = false;  ///< Force check even if previous quality is valid.
            DEPTHAI_SERIALIZE_DECL(CalibrationQuality, force);
        };

        /**
         * @brief Command to start dynamic calibration with periodic operations.
         *
         * @param loadImagePeriod How often image loading should occur (seconds)
         * @param calibrationPeriod How often calibration should run (seconds)
         */
        struct StartCalibration {
            /**
             * @brief Command with the default periods: 0.5 s between image loads, 5 s between calibration cycles.
             */
            explicit StartCalibration() = default;

            /**
             * @brief Command with the given periods.
             *
             * @param loadImagePeriod How often image loading should occur
             * @param calibrationPeriod How often calibration should run
             * @param keepCameraCenters Keep the position of the cameras
             */
            explicit StartCalibration(std::chrono::duration<float> loadImagePeriod,
                                      std::chrono::duration<float> calibrationPeriod = std::chrono::duration<float>(5.0f),
                                      bool keepCameraCenters = true)
                : loadImagePeriod(loadImagePeriod.count()), calibrationPeriod(calibrationPeriod.count()), keepCameraCenters(keepCameraCenters) {}

            [[deprecated("Use StartCalibration(std::chrono::duration<float>, std::chrono::duration<float>, bool)")]] explicit StartCalibration(
                float loadImagePeriod, float calibrationPeriod = 5.0f, bool keepCameraCenters = true)
                : StartCalibration(std::chrono::duration<float>(loadImagePeriod), std::chrono::duration<float>(calibrationPeriod), keepCameraCenters) {}

            float loadImagePeriod = 0.5f;    ///< Seconds between image loads.
            float calibrationPeriod = 5.0f;  ///< Seconds between calibration cycles.
            bool keepCameraCenters = true;   ///< Keep the position of the cameras.

            DEPTHAI_SERIALIZE_DECL(StartCalibration, loadImagePeriod, calibrationPeriod, keepCameraCenters);
        };

        /**
         * @brief Command to stop a running dynamic calibration process.
         */
        struct StopCalibration {
            DEPTHAI_SERIALIZE_EMPTY(StopCalibration);
        };

        /**
         * @brief Command to load a single image for calibration.
         *
         * Useful for manual step-by-step calibration sequences.
         */
        struct LoadImage {
            DEPTHAI_SERIALIZE_EMPTY(LoadImage);
        };

        /**
         * @brief Command to apply a new calibration to the device.
         * On RVC2, calibrations with distortion refinements are applied at runtime only, even when flashing is requested.
         */
        struct ApplyCalibration {
            ApplyCalibration() = default;
            explicit ApplyCalibration(const CalibrationHandler& calibration, bool flash = false) : calibration(calibration), flash(flash) {}

            CalibrationHandler calibration;  ///< Calibration data to apply.
            bool flash = false;
            DEPTHAI_SERIALIZE_DECL(ApplyCalibration, calibration, flash);
        };

        /**
         * @brief Command to reset accumulated calibration and quality data.
         */
        struct ResetData {
            DEPTHAI_SERIALIZE_EMPTY(ResetData);
        };

        /**
         * @brief Command to select the calibration performance mode.
         */
        struct SetPerformanceMode {
            SetPerformanceMode() : performanceMode(PerformanceMode::DEFAULT) {}
            explicit SetPerformanceMode(PerformanceMode performanceMode) : performanceMode(performanceMode) {}

            PerformanceMode performanceMode;  ///< Desired performance mode.
            DEPTHAI_SERIALIZE_DECL(SetPerformanceMode, performanceMode);
        };
    };

    /**
     * @brief Variant type representing a single calibration command.
     *
     * Only one command may be active at any time. If no command is present,
     * the variant contains `std::monostate`.
     */
    using Command = std::variant<std::monostate,                      ///< No command
                                 Commands::Calibrate,                 ///< Run calibration
                                 Commands::CalibrationQuality,        ///< Run calibration quality check
                                 Commands::StartCalibration,          ///< Start periodic calibration
                                 Commands::StopCalibration,           ///< Stop calibration
                                 Commands::LoadImage,                 ///< Load an image
                                 Commands::ApplyCalibration,          ///< Apply calibration data
                                 Commands::ResetData,                 ///< Reset calibration data
                                 Commands::SetPerformanceMode,        ///< Set performance mode
                                 Commands::ComputeCalibrationMetrics  ///< Compute reprojection errot and confidence
                                 >;

    Command command{};

    DynamicCalibrationControl() {}

    explicit DynamicCalibrationControl(Command cmd) : command(std::move(cmd)) {}

    ~DynamicCalibrationControl() override;

    /**
     * @brief Create a command that triggers a full calibration run.
     *
     * @param force If true, force calibration even if the quality check passes.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> calibrate(bool force = false, bool keepCameraCenters = true) {
        return std::make_shared<DynamicCalibrationControl>(Commands::Calibrate{force, keepCameraCenters});
    }

    /**
     * @brief Create a command to request a calibration quality check.
     *
     * @param force If true, force execution even if conditions are not ideal.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> calibrationQuality(bool force = false) {
        return std::make_shared<DynamicCalibrationControl>(Commands::CalibrationQuality{force});
    }

    /**
     * @brief Create a command to compute metrics for a given calibration.
     *
     * This command instructs the device to evaluate the supplied calibration data
     * and compute metrics such as calibrationConfidence and dataConfidence.
     *
     * @param calibration Calibration data to evaluate.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */

    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> computeCalibrationMetrics(dai::CalibrationHandler& calibration) {
        return std::make_shared<DynamicCalibrationControl>(Commands::ComputeCalibrationMetrics{calibration});
    }

    /**
     * @brief Start periodic dynamic calibration.
     *
     * @param loadImagePeriod How often images should be loaded, in seconds.
     * @param calibrationPeriod How often a new calibration should be executed, in seconds.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[deprecated(
        "Use startCalibration(std::chrono::duration<float>, std::chrono::duration<float>, bool), or startCalibration() for the default "
        "periods")]] [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl>
    startCalibration(float loadImagePeriod, float calibrationPeriod = 5.0f, bool keepCameraCenters = true) {
        return startCalibration(std::chrono::duration<float>(loadImagePeriod), std::chrono::duration<float>(calibrationPeriod), keepCameraCenters);
    }

    /**
     * @brief Start periodic dynamic calibration with the default periods: 0.5 s between image loads, 5 s between calibrations.
     *
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> startCalibration() {
        return std::make_shared<DynamicCalibrationControl>(Commands::StartCalibration{});
    }

    /**
     * @brief Start periodic dynamic calibration.
     *
     * @param loadImagePeriod How often images should be loaded.
     * @param calibrationPeriod How often a new calibration should be executed.
     * @param keepCameraCenters Keep the position of the cameras.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> startCalibration(
        std::chrono::duration<float> loadImagePeriod,
        std::chrono::duration<float> calibrationPeriod = std::chrono::duration<float>(5.0f),
        bool keepCameraCenters = true) {
        return std::make_shared<DynamicCalibrationControl>(Commands::StartCalibration{loadImagePeriod, calibrationPeriod, keepCameraCenters});
    }

    /**
     * @brief Stop a running dynamic calibration session.
     *
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> stopCalibration() {
        return std::make_shared<DynamicCalibrationControl>(Commands::StopCalibration{});
    }

    /**
     * @brief Request manual image loading for calibration.
     *
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> loadImage() {
        return std::make_shared<DynamicCalibrationControl>(Commands::LoadImage{});
    }

    /**
     * @brief Apply a new calibration to the system.
     *
     * @param calibration Calibration data to apply.
     * @param flash Request EEPROM persistence. On RVC2, calibrations with distortion refinements are applied at runtime only.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> applyCalibration(const CalibrationHandler& calibration, bool flash = false) {
        return std::make_shared<DynamicCalibrationControl>(Commands::ApplyCalibration{calibration, flash});
    }

    /**
     * @brief Reset internal calibration-related data.
     *
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> resetData() {
        return std::make_shared<DynamicCalibrationControl>(Commands::ResetData{});
    }

    /**
     * @brief Set the performance mode for dynamic calibration.
     *
     * @param mode Performance mode to use. Defaults to PerformanceMode::DEFAULT.
     * @return Shared pointer to a DynamicCalibrationControl command.
     */
    [[nodiscard]] static std::shared_ptr<DynamicCalibrationControl> setPerformanceMode(PerformanceMode mode = PerformanceMode::DEFAULT) {
        return std::make_shared<DynamicCalibrationControl>(Commands::SetPerformanceMode{mode});
    }

    void serialize(std::vector<std::uint8_t>& metadata, DatatypeEnum& datatype) const override;

    DatatypeEnum getDatatype() const override {
        return DatatypeEnum::DynamicCalibrationControl;
    }

    DEPTHAI_SERIALIZE_DECL(DynamicCalibrationControl, Buffer::sequenceNum, Buffer::ts, Buffer::tsDevice, Buffer::tsSystem, command);
};

inline std::string toString(DynamicCalibrationControl::PerformanceMode mode) {
    switch(mode) {
        case DynamicCalibrationControl::PerformanceMode::DEFAULT:
            return "DEFAULT";
        case DynamicCalibrationControl::PerformanceMode::STATIC_SCENERY:
            return "STATIC_SCENERY";
        case DynamicCalibrationControl::PerformanceMode::OPTIMIZE_SPEED:
            return "OPTIMIZE_SPEED";
        case DynamicCalibrationControl::PerformanceMode::OPTIMIZE_PERFORMANCE:
            return "OPTIMIZE_PERFORMANCE";
        case DynamicCalibrationControl::PerformanceMode::SKIP_CHECKS:
            return "SKIP_CHECKS";
        case DynamicCalibrationControl::PerformanceMode::RELAXED_COVERAGE:
            return "RELAXED_COVERAGE";
        default:
            return "UNKNOWN";
    }
}

}  // namespace dai
