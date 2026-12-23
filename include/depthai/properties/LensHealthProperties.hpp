#pragma once

#include "depthai/pipeline/datatype/LensHealthConfig.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

/** Specify properties for LensHealth. */
struct LensHealthProperties : PropertiesSerializable<Properties, LensHealthProperties> {
    /** Initial configuration used until a message arrives on inputConfig. */
    LensHealthConfig initialConfig = {};

    /** Whether to wait for a config message on inputConfig before processing each frame. */
    bool inputConfigSync = false;

    ~LensHealthProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(LensHealthProperties, initialConfig, inputConfigSync);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::LensHealthProperties>;
