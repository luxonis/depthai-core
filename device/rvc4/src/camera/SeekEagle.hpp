#pragma once

#include <cstdint>
#include <memory>
#include <string>

#include "CameraSensor.hpp"
#include "depthai/pipeline/datatype/ThermalConfig.hpp"

namespace dai {
namespace gate {

namespace seek_eagle {

constexpr int kOutputWidth = 320;  // size of the Seek SDK's temperature, color and raw frames
constexpr int kOutputHeight = 240;
constexpr unsigned kFlashPassthroughWidth = 324;
constexpr uint32_t kFlashWireWidth = 2 * kFlashPassthroughWidth;  // sensor mode of the flash capture, which discovery hides
constexpr uint32_t kFlashCaptureHeight = 492;

void setup(CameraBoardSocket socket, bool temperature, bool color, bool raw, const dai::ThermalConfig& initialConfig);

bool start(std::shared_ptr<spdlog::async_logger> logger, int timeoutMs, int cameraId, int flashSensorMode, CameraBoardSocket socket);

void cancelStart(CameraBoardSocket socket);

void attach(CameraBoardSocket socket, CameraSensor::FrameCallback cb);

void submitWireFrame(CameraBoardSocket socket,
                     const uint8_t* data,
                     uint32_t width,
                     uint32_t height,
                     int stride,
                     const dai::Timestamp& ts,
                     uint64_t seq,
                     const dai::ImgFrame::CameraSettings& cam,
                     const std::string& output);

void configure(CameraBoardSocket socket, const dai::ThermalConfig& config);

unsigned long clearLenientRx();

void prepareSupplies();

void shutdown();  // stops the Seek SDK's threads; after the pipeline stopped, before the loggers shut down

}  // namespace seek_eagle
}  // namespace gate
}  // namespace dai
