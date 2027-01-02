#pragma once

#include <functional>
#include <stdexcept>
#include <utility>

#include "depthai/pipeline/node/ImageManip.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utilities/WorkerScope.hpp"
#include "utility/DistortionRefinementUtils.hpp"

namespace dai {
namespace gate {

class ImageManip : public ::dai::node::ImageManip {
    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

   public:
    constexpr static const char* NAME = node::ImageManip::NAME;
    ImageManip() : ImageManip(std::make_unique<dai::node::ImageManip::Properties>()) {}
    ImageManip(std::unique_ptr<Properties> props) : dai::node::ImageManip(std::move(props)) {}
    bool runOnHost() const override {
        return true;
    }
    void run() override;
};

class ManipResizer {
   private:
    Node::Output& outQ;
    ImageManipConfig cfg;
    std::optional<float> alphaScaling;
    std::function<void()> onFailure;
    std::shared_ptr<spdlog::async_logger> workerLogger;

   public:
    MessageQueue inQ;
    std::optional<dai::utility::ImageRefinementLookup> refinements;

    ManipResizer() = delete;
    ManipResizer(ImageManipConfig cfg, Node::Output& output, std::function<void()> onFailure = {})
        : ManipResizer(std::move(cfg), std::nullopt, output, std::move(onFailure)) {}
    ManipResizer(ImageManipConfig cfg, std::optional<float> alphaScaling, Node::Output& output, std::function<void()> onFailure = {})
        : outQ(output),
          cfg(std::move(cfg)),
          alphaScaling(alphaScaling),
          onFailure(std::move(onFailure)),
          worker([this]() { inQ.close(); },
                 [this](const std::exception& e) {
                     if(workerLogger) {
                         workerLogger->error("Resizer encountered an error: {}", e.what());
                     }
                     if(this->onFailure) {
                         this->onFailure();
                     }
                 }) {}

    void runThreadedResizer(int numFramesPool,
                            std::function<std::shared_ptr<ImgFrame>(std::shared_ptr<ImgFrame>)> prepareSend,
                            bool useCpu,
                            std::shared_ptr<spdlog::async_logger> logger);

    void stop();
    void join();

   private:
    WorkerScope worker;
};

}  // namespace gate
}  // namespace dai
