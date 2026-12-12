#include "depthai/properties/Properties.hpp"

#include "depthai/properties/AlignProperties.hpp"
#include "depthai/properties/AprilTagProperties.hpp"
#include "depthai/properties/BenchmarkInProperties.hpp"
#include "depthai/properties/BenchmarkOutProperties.hpp"
#include "depthai/properties/CameraProperties.hpp"
#include "depthai/properties/CastProperties.hpp"
#include "depthai/properties/ColorCameraProperties.hpp"
#include "depthai/properties/DetectionParserProperties.hpp"
#include "depthai/properties/DeviceNodeGroupProperties.hpp"
#include "depthai/properties/EdgeDetectorProperties.hpp"
#include "depthai/properties/FeatureTrackerProperties.hpp"
#include "depthai/properties/GPUStereoProperties.hpp"
#include "depthai/properties/GateProperties.hpp"
#include "depthai/properties/GlobalProperties.hpp"
#include "depthai/properties/IMUProperties.hpp"
#include "depthai/properties/ImageAlignProperties.hpp"
#include "depthai/properties/ImageManipProperties.hpp"
#include "depthai/properties/MessageDemuxProperties.hpp"
#include "depthai/properties/MonoCameraProperties.hpp"
#include "depthai/properties/NeuralDepthProperties.hpp"
#include "depthai/properties/NeuralNetworkProperties.hpp"
#include "depthai/properties/ObjectTrackerProperties.hpp"
#include "depthai/properties/PointCloudProperties.hpp"
#include "depthai/properties/RectificationProperties.hpp"
#include "depthai/properties/SPIInProperties.hpp"
#include "depthai/properties/SPIOutProperties.hpp"
#include "depthai/properties/ScriptProperties.hpp"
#include "depthai/properties/SegmentationParserProperties.hpp"
#include "depthai/properties/SpatialDetectionNetworkProperties.hpp"
#include "depthai/properties/SpatialLocationCalculatorProperties.hpp"
#include "depthai/properties/StereoDepthProperties.hpp"
#include "depthai/properties/SyncProperties.hpp"
#include "depthai/properties/SystemLoggerProperties.hpp"
#include "depthai/properties/ThermalProperties.hpp"
#include "depthai/properties/ToFProperties.hpp"
#include "depthai/properties/UVCProperties.hpp"
#include "depthai/properties/VideoEncoderProperties.hpp"
#include "depthai/properties/VppProperties.hpp"
#include "depthai/properties/WarpProperties.hpp"
#include "depthai/properties/internal/PipelineEventAggregationProperties.hpp"
#include "depthai/properties/internal/XLinkInProperties.hpp"
#include "depthai/properties/internal/XLinkOutProperties.hpp"

// RVC2_FW does not need these properties
#ifndef RVC2_FW
    #include "depthai/properties/ImageFiltersProperties.hpp"

    #ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
        #include "depthai/properties/AutoCalibrationProperties.hpp"
        #include "depthai/properties/DynamicCalibrationProperties.hpp"
    #endif
#endif

namespace dai {

Properties::~Properties() = default;

namespace internal {
XLinkInProperties::~XLinkInProperties() = default;
XLinkOutProperties::~XLinkOutProperties() = default;
}  // namespace internal

AprilTagProperties::~AprilTagProperties() = default;
BenchmarkInProperties::~BenchmarkInProperties() = default;
BenchmarkOutProperties::~BenchmarkOutProperties() = default;
CameraProperties::~CameraProperties() = default;
ColorCameraProperties::~ColorCameraProperties() = default;
DetectionParserProperties::~DetectionParserProperties() = default;
EdgeDetectorProperties::~EdgeDetectorProperties() = default;
GateProperties::~GateProperties() = default;
RectificationProperties::~RectificationProperties() = default;
NeuralDepthProperties::~NeuralDepthProperties() = default;
GPUStereoProperties::~GPUStereoProperties() = default;
FeatureTrackerProperties::~FeatureTrackerProperties() = default;
IMUProperties::~IMUProperties() = default;
ImageAlignProperties::~ImageAlignProperties() = default;
AlignProperties::~AlignProperties() = default;
ImageManipProperties::~ImageManipProperties() = default;
DeviceNodeGroupProperties::~DeviceNodeGroupProperties() = default;
MessageDemuxProperties::~MessageDemuxProperties() = default;
MonoCameraProperties::~MonoCameraProperties() = default;
NeuralNetworkProperties::~NeuralNetworkProperties() = default;
ObjectTrackerProperties::~ObjectTrackerProperties() = default;
PipelineEventAggregationProperties::~PipelineEventAggregationProperties() = default;
PointCloudProperties::~PointCloudProperties() = default;
SPIInProperties::~SPIInProperties() = default;
SPIOutProperties::~SPIOutProperties() = default;
ScriptProperties::~ScriptProperties() = default;
SpatialDetectionNetworkProperties::~SpatialDetectionNetworkProperties() = default;
SpatialLocationCalculatorProperties::~SpatialLocationCalculatorProperties() = default;
SegmentationParserProperties::~SegmentationParserProperties() = default;
StereoDepthProperties::~StereoDepthProperties() = default;
SyncProperties::~SyncProperties() = default;
SystemLoggerProperties::~SystemLoggerProperties() = default;
ThermalProperties::~ThermalProperties() = default;
ToFProperties::~ToFProperties() = default;
UVCProperties::~UVCProperties() = default;

// libnop requires an exact field count. Keep AUTO byte-compatible with existing
// firmware and accept pipelines from hosts predating the frame mode setting.
struct LegacyVideoEncoderProperties : VideoEncoderProperties {
    ~LegacyVideoEncoderProperties() override;

    // Read integers before converting the legacy record. Optimized AArch64
    // builds otherwise kept the local copy's default enum values.
    std::int32_t profileId = 0;
    std::int32_t rateControlId = 0;
};
LegacyVideoEncoderProperties::~LegacyVideoEncoderProperties() = default;

NOP_EXTERNAL_STRUCTURE(LegacyVideoEncoderProperties,
                       bitrate,
                       keyframeFrequency,
                       maxBitrate,
                       numBFrames,
                       numFramesPool,
                       outputFrameSize,
                       profileId,
                       quality,
                       lossless,
                       rateControlId,
                       frameRate);

void VideoEncoderProperties::serialize(std::vector<std::uint8_t>& data, SerializationType type) const {
    if(type == SerializationType::LIBNOP && frameMode == FrameMode::AUTO) {
        LegacyVideoEncoderProperties legacy;
        static_cast<VideoEncoderProperties&>(legacy) = *this;
        legacy.profileId = static_cast<int>(profile);
        legacy.rateControlId = static_cast<int>(rateCtrlMode);
        utility::serialize(legacy, data);
    } else {
        utility::serialize(*this, data, type);
    }
}

template <>
bool utility::deserialize<SerializationType::LIBNOP>(const std::uint8_t* data, std::size_t size, VideoEncoderProperties& properties) {
    nop::Deserializer<nop::BufferReader> reader{data, size};
    const auto status = reader.Read(&properties);
    if(status) return true;
    if(status.error() != nop::ErrorStatus::InvalidMemberCount) {
#ifdef DEPTHAI_EXCEPTIONS
        throw std::runtime_error(status.GetErrorMessage());
#else
        return false;
#endif
    }
    LegacyVideoEncoderProperties legacy;
    if(!utility::deserialize(data, size, legacy)) return false;
    properties = legacy;
    properties.profile = static_cast<VideoEncoderProperties::Profile>(legacy.profileId);
    properties.rateCtrlMode = static_cast<VideoEncoderProperties::RateControlMode>(legacy.rateControlId);
    return true;
}

VideoEncoderProperties::~VideoEncoderProperties() = default;
WarpProperties::~WarpProperties() = default;
GlobalProperties::~GlobalProperties() = default;
DeviceProperties::~DeviceProperties() = default;
CastProperties::~CastProperties() = default;
VppProperties::~VppProperties() = default;

// RVC2_FW does not need these properties
#ifndef RVC2_FW

ImageFiltersProperties::~ImageFiltersProperties() = default;
ToFDepthConfidenceFilterProperties::~ToFDepthConfidenceFilterProperties() = default;

    #ifdef DEPTHAI_HAVE_DYNAMIC_CALIBRATION_SUPPORT
DynamicCalibrationProperties::~DynamicCalibrationProperties() = default;
AutoCalibrationProperties::~AutoCalibrationProperties() = default;
    #endif

#endif

}  // namespace dai
