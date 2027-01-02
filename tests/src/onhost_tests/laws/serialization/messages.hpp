#pragma once
#include "depthai/pipeline/datatype/GateControl.hpp"
#include "depthai/pipeline/datatype/ImgAnnotations.hpp"
#include "fields.hpp"
#include "pipeline/datatype/PacketizedData.hpp"

namespace beta = dai::beta;
// clang-format off
using Messages = Types<
    dai::Buffer, dai::ImgFrame, dai::EncodedFrame, dai::SegmentationMask, dai::GateControl, dai::NNData, dai::ImageManipConfig, dai::CameraControl,
    dai::ImgDetections, dai::SpatialImgDetections, dai::SystemInformation, dai::SystemInformationRVC4, dai::SpatialLocationCalculatorConfig,
    dai::SpatialLocationCalculatorData, dai::EdgeDetectorConfig, dai::AprilTagConfig, dai::AprilTags, dai::Tracklets, dai::IMUData,
    dai::StereoDepthConfig, dai::NeuralDepthConfig, dai::GPUStereoConfig, dai::FeatureTrackerConfig, dai::ThermalConfig, dai::ToFConfig,
    dai::TrackedFeatures, dai::BenchmarkReport, dai::MessageGroup, dai::MapData, dai::TransformData, dai::PointCloudConfig, dai::PointCloudData,
    dai::RGBDData, dai::ImageAlignConfig, dai::ImgAnnotations, dai::ImageFiltersConfig, dai::ToFDepthConfidenceFilterConfig, dai::ObjectTrackerConfig,
    dai::DynamicCalibrationControl, dai::DynamicCalibrationResult, dai::AutoCalibrationConfig, dai::AutoCalibrationResult, dai::CalibrationQuality,
    dai::CalibrationMetrics, dai::CoverageData, dai::SegmentationParserConfig, dai::PipelineEvent, dai::PipelineState,
    dai::PipelineEventAggregationConfig, dai::VppConfig, dai::PacketizedData, dai::AlignConfig, dai::ImgDetectionsFilterConfig, beta::Classifications,
    beta::Keypoints, beta::Clusters, beta::Map2D, beta::Lines, beta::Predictions, beta::FastSAMParserConfig, beta::HRNetParserConfig,
    beta::MLSDParserConfig, beta::MPPalmDetectionParserConfig, beta::PPTextDetectionParserConfig, beta::RFDETRParserConfig, beta::SCRFDParserConfig,
    beta::SuperAnimalParserConfig, beta::YuNetParserConfig, beta::ClassificationSequenceParserConfig, beta::MapOutputParserConfig,
    beta::XFeatMonoParserConfig, beta::XFeatStereoParserConfig, dai::DetectionParserConfig, dai::Odometry, beta::MultiDeviceCalibrationControl,
    beta::MultiDeviceCalibrationResult, dai::SyncConfig, dai::RecordControl, dai::RecordStatus>;
// clang-format on
