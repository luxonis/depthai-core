#pragma once

#include "depthai/pipeline/node/Warp.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/node/Warp/rvc4/WarpDispatcherRvc4.hpp"
#include "vendor/DeviceError.hpp"

namespace dai {
namespace gate {
class Warp : public ::dai::node::Warp {
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    std::unique_ptr<WarpDispatcher> warpDispatcher;
    dai::WarpProperties warpConfig;

   public:
    constexpr static const char* NAME = node::Warp::NAME;
    Warp() : Warp(std::make_unique<dai::node::Warp::Properties>()) {}
    Warp(std::unique_ptr<Properties> props) : dai::node::Warp(std::move(props)) {
        // Fails the pipeline build on the host; a throw in run() only stops the node
        dai::device::toDeviceInterpolation(properties.interpolation);
    }
    bool runOnHost() const override {
        return true;
    }
    void run() override;
};

}  // namespace gate
}  // namespace dai
