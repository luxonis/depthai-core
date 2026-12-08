#pragma once

#include <spdlog/async_logger.h>

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "camera/CameraSensor.hpp"
#include "depthai/common/ImgTransformations.hpp"
#include "depthai/pipeline/node/Thermal.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace gate {

class Thermal : public node::Thermal {
   public:
    constexpr static const char* NAME = node::Thermal::NAME;

    Thermal() = delete;
    Thermal(std::unique_ptr<Properties> props) : node::Thermal(std::move(props)) {}

    bool runOnHost() const override {
        return true;
    }

    void buildStage2() override;
    void buildStage3() override;
    void run() override;
    void stop() override;

   private:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;
    std::unique_ptr<CameraSensor> cameraSensor;
    CameraBoardSocket socket{CameraBoardSocket::AUTO};
    std::string deviceId;
    ImgTransformation transformation;
    std::pair<int, int> transformationSize{0, 0};
    uint32_t transformationEepromId{0};
    uint32_t multiDeviceGeneration{0};
    bool warnedForMultiDeviceMismatch{false};
    bool warnedForNoCalibration{false};
    struct Timestamps {
        uint64_t seq{UINT64_MAX};
        std::chrono::nanoseconds device{}, host{};
        std::optional<std::chrono::nanoseconds> system;
    } timestamps;

    void sendFrame(CameraSensor::FrameCallbackArgs args);
};

}  // namespace gate
}  // namespace dai
