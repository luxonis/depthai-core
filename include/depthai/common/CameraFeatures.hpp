#pragma once

#include "depthai/common/CameraBoardSocket.hpp"
#include "depthai/common/CameraImageOrientation.hpp"
#include "depthai/common/CameraSensorType.hpp"
#include "depthai/common/Rect.hpp"
#include "depthai/common/optional.hpp"
#include "depthai/utility/Serialization.hpp"

namespace dai {

/**
 * Sensor config
 */
struct CameraSensorConfig {
    std::int32_t width = -1, height = -1;
    float minFps = -1, maxFps = -1;
    /// Sensor active view area in physical area [pixels]
    Rect fov;
    CameraSensorType type;
    bool hdr = false;
    bool hfr = false;
};
DEPTHAI_SERIALIZE_EXT_DECL(CameraSensorConfig, width, height, minFps, maxFps, fov, type, hdr, hfr);

/**
 * CameraFeatures structure
 *
 * Characterizes detected cameras on board
 */
struct CameraFeatures {
    /**
     * Board socket where the camera was detected
     */
    CameraBoardSocket socket = CameraBoardSocket::AUTO;
    /**
     * Camera sensor name, e.g: "IMX378", "OV9282"
     */
    std::string sensorName;
    /**
     * Maximum sensor resolution
     */
    std::int32_t width = -1, height = -1;
    /**
     * Default camera orientation, board dependent
     */
    CameraImageOrientation orientation = CameraImageOrientation::AUTO;
    /**
     * List of supported types of processing for the given camera.
     *
     * For some sensors it's not possible to determine if they are color or mono
     * (e.g. OV9782 and OV9282), so this could return more than one entry
     */
    std::vector<CameraSensorType> supportedTypes;
    /**
     *  Whether an autofocus VCM IC was detected
     */
    bool hasAutofocusIC = false;
    /**
     *  Whether camera has auto focus capabilities, or is a fixed focus lens
     */
    bool hasAutofocus = false;
    /**
     * Camera name or alias
     */
    std::string name;
    /**
     * Additional camera names or aliases
     */
    std::vector<std::string> additionalNames;
    /**
     * Available sensor configs
     */
    std::vector<CameraSensorConfig> configs;

    std::optional<CameraSensorConfig> calibrationResolution = std::nullopt;

    /**
     * Whether the sensor can follow the hardware frame sync (FSYNC) pulse. Without it, AUTO frame sync uses TIME_PTP on RVC4.
     * True when the device does not report it.
     */
    bool hasHardwareFrameSync = true;

    /**
     * Whether the sensor reports its temperature (ImgFrame::getSensorTemperature()).
     * Empty when the device does not report it (RVC2, or an RVC4 OS without the CamX sidechannel function).
     */
    std::optional<bool> hasTemperatureReadout = std::nullopt;

    DEPTHAI_SERIALIZE_DECL(CameraFeatures,
                           socket,
                           sensorName,
                           width,
                           height,
                           orientation,
                           supportedTypes,
                           hasAutofocusIC,
                           hasAutofocus,
                           name,
                           additionalNames,
                           configs,
                           calibrationResolution,
                           hasHardwareFrameSync,
                           hasTemperatureReadout);
};

}  // namespace dai

inline std::ostream& operator<<(std::ostream& out, const dai::CameraFeatures& camera) {
    out << "{socket: " << camera.socket << ", ";
    out << "sensorName: " << camera.sensorName << ", ";
    out << "width: " << camera.width << ", ";
    out << "height: " << camera.height << ", ";
    out << "supportedTypes: [";
    for(size_t i = 0; i < camera.supportedTypes.size(); i++) {
        if(i != 0) {
            out << ", ";
        }
        out << camera.supportedTypes[i];
    }
    out << "], ";
    out << "hasAutofocus: " << camera.hasAutofocus << ", ";
    out << "hasAutofocusIC: " << camera.hasAutofocusIC << ", ";
    out << "hasHardwareFrameSync: " << camera.hasHardwareFrameSync << ", ";
    out << "hasTemperatureReadout: " << (camera.hasTemperatureReadout ? (*camera.hasTemperatureReadout ? "1" : "0") : "unknown") << ", ";
    out << "name: " << camera.name << "}";

    return out;
}

inline std::ostream& operator<<(std::ostream& out, const std::vector<dai::CameraFeatures>& cameras) {
    out << "[";
    for(size_t i = 0; i < cameras.size(); i++) {
        if(i != 0) {
            out << ", ";
        }
        out << cameras.at(i);
    }
    out << "]";

    return out;
}

inline std::ostream& operator<<(std::ostream& out, const dai::CameraSensorConfig& config) {
    out << "{width: " << config.width << ", ";
    out << "height: " << config.height << ", ";
    out << "minFps: " << config.minFps << ", ";
    out << "maxFps: " << config.maxFps << ", ";
    out << "type: " << config.type << ", ";
    out << "fov: " << "{x:" << config.fov.x << ", ";
    out << "y: " << config.fov.y << ", ";
    out << "width: " << config.fov.width << ", ";
    out << "height: " << config.fov.height << "}";
    out << ", hdr: " << config.hdr << ", ";
    out << "hfr: " << config.hfr;
    out << "}";
    return out;
}

inline std::ostream& operator<<(std::ostream& out, const std::vector<dai::CameraSensorConfig>& configs) {
    out << "[";
    for(size_t i = 0; i < configs.size(); i++) {
        if(i != 0) {
            out << ", ";
        }
        out << configs.at(i);
    }
    out << "]";

    return out;
}
