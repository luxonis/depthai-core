#pragma once

#include <cstdint>

#include "depthai/beta/datatype/ToFStereoFusionConfig.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai::beta {

struct ToFStereoFusionProperties : PropertiesSerializable<Properties, ToFStereoFusionProperties> {
    ToFStereoFusionConfig initialConfig;

    /** Width of the images that the fusion network takes. The fused depth has the same size. */
    uint32_t networkWidth = 1280;
    /** Height of the images that the fusion network takes. */
    uint32_t networkHeight = 800;

    ~ToFStereoFusionProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(ToFStereoFusionProperties, initialConfig, networkWidth, networkHeight);

}  // namespace dai::beta

extern template struct dai::PropertiesSerializable<dai::Properties, dai::beta::ToFStereoFusionProperties>;
