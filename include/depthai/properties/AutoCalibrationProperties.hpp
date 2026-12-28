
#pragma once
#include "depthai/pipeline/datatype/AutoCalibrationConfig.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

struct AutoCalibrationProperties : PropertiesSerializable<Properties, AutoCalibrationProperties> {
    AutoCalibrationConfig initialConfig;
    /// Set when the DynamicCalibration subnode has world constraints, which a node on the device cannot ask it for.
    bool hasWorldConstraints = false;

    ~AutoCalibrationProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(AutoCalibrationProperties, initialConfig, hasWorldConstraints);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::AutoCalibrationProperties>;
