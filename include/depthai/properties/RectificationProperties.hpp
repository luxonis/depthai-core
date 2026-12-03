#pragma once

#include "depthai/common/optional.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

struct RectificationProperties : PropertiesSerializable<Properties, RectificationProperties> {
    std::optional<uint32_t> outputWidth, outputHeight;
    bool enableRectification = true;
    /** Optional undistortion scaling. Unset preserves the input camera intrinsics. */
    std::optional<float> alphaScaling = std::nullopt;
    ~RectificationProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(RectificationProperties, outputWidth, outputHeight, enableRectification, alphaScaling);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::RectificationProperties>;
