#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <depthai/beta/node/ToFStereoFusion.hpp>
#include <depthai/pipeline/datatype/ImgFrame.hpp>
#include <depthai/pipeline/datatype/MessageGroup.hpp>
#include <depthai/pipeline/datatype/NNData.hpp>
#include <deque>
#include <exception>
#include <memory>
#include <mutex>
#include <opencv2/core.hpp>
#include <vector>

#include "../ImageAlign/ImageAlignCpuExecutor.hpp"
#include "pipeline/Pool.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "pipeline/utilities/ToFStereoFusion/ToFStereoFusionProcessing.hpp"

namespace dai::gate {

class ToFStereoFusion : public dai::beta::node::ToFStereoFusion {
   public:
    constexpr static const char* NAME = beta::node::ToFStereoFusion::NAME;

    ToFStereoFusion() : ToFStereoFusion(std::make_unique<Properties>()) {}
    explicit ToFStereoFusion(std::unique_ptr<Properties> props) : dai::beta::node::ToFStereoFusion(std::move(props)) {}

    std::shared_ptr<spdlog::async_logger>& logger = ThreadedNode::pimpl->logger;

    bool runOnHost() const override {
        return true;
    }
    void run() override;

   private:
    using Processor = detail::ToFStereoFusionProcessor;

    struct Geometry {                // Changes only with the calibration. A frame keeps its own reference, so both threads can use it
        float focalBaseline = 0.0f;  // Pixels times millimeters
        ImgTransformation left, right;
        cv::Rect outputRegion;
        ImgTransformation outputTransformation;
    };
    struct NetworkInput {
        std::shared_ptr<NNData> data;
        cv::Mat left, right;
        Processor::NetworkInputs tof{};
        Processor processor;  // Keeps ToF data from pack() until compose()
    };
    struct PendingFrame {
        std::shared_ptr<NetworkInput> input;
        std::shared_ptr<Geometry> geometry;
        std::shared_ptr<ImgFrame> left;
        std::chrono::steady_clock::time_point start;
    };

    static std::shared_ptr<NetworkInput> createNetworkInput();
    PendingFrame prepare(MessageGroup& group, std::shared_ptr<NetworkInput> input);
    void compose(const PendingFrame& frame, const NNData& result);
    void composeLoop();
    void alignTargetLoop();
    void updateGeometry(const ImgFrame& left, const ImgFrame& right);
    void setOutputRegion(Geometry& target);

    ImageAlignCpuExecutor prepareExecutor, composeExecutor;
    std::shared_ptr<Geometry> geometry;
    std::shared_ptr<Pool<ImgFrame>> depthFrames;
    std::shared_ptr<Pool<ImgFrame>> confidenceFrames;
    bool confidenceLinked = true;  // Set before the threads start

    std::mutex mutex;  // Guards the members below, which the two threads share
    std::condition_variable inputReturned;
    std::vector<std::shared_ptr<NetworkInput>> freeInputs;
    std::deque<PendingFrame> pendingFrames;  // Sent to the network, oldest first
    bool composeStopped = false;
    std::exception_ptr composeError;
    std::exception_ptr alignTargetError;
};

}  // namespace dai::gate
