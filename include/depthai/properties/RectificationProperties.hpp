#pragma once

#include "depthai/common/RectificationModel.hpp"
#include "depthai/common/optional.hpp"
#include "depthai/properties/Properties.hpp"

namespace dai {

struct RectificationProperties : PropertiesSerializable<Properties, RectificationProperties> {
    std::optional<uint32_t> outputWidth, outputHeight;
    bool enableRectification = true;
    /// Lens model used for rectification
    RectificationModel rectificationModel = RectificationModel::OPENCV;
    ~RectificationProperties() override;
};

DEPTHAI_SERIALIZE_EXT_DECL(RectificationProperties, outputWidth, outputHeight, enableRectification, rectificationModel);

}  // namespace dai

extern template struct dai::PropertiesSerializable<dai::Properties, dai::RectificationProperties>;
