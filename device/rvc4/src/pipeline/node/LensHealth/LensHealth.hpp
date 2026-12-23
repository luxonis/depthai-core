#pragma once

#include <spdlog/async_logger.h>

#include <memory>

#include "depthai/pipeline/node/LensHealth.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"

namespace dai {
namespace gate {

class LensHealth : public ::dai::node::LensHealth {
   public:
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;
    constexpr static const char* NAME = node::LensHealth::NAME;
    LensHealth() : LensHealth(std::make_unique<LensHealth::Properties>()) {}
    explicit LensHealth(std::unique_ptr<Properties> props) : ::dai::node::LensHealth(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }
};

}  // namespace gate
}  // namespace dai
