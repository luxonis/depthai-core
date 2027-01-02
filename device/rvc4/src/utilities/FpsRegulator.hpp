#pragma once

#include <spdlog/async_logger.h>

#include <functional>
#include <memory>

#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utilities/WorkerScope.hpp"

namespace dai {
namespace gate {

class FpsRegulator {
   public:
    using Convert = std::function<std::shared_ptr<ImgFrame>(std::shared_ptr<ImgFrame>)>;

    MessageQueue inQueue;

    FpsRegulator(float inputFps,
                 float outputFps,
                 Node::Output* output,
                 Convert convert,
                 std::shared_ptr<spdlog::async_logger> logger,
                 std::function<void()> onFailure = {});
    FpsRegulator(float inputFps, float outputFps, MessageQueue* output, std::shared_ptr<spdlog::async_logger> logger, std::function<void()> onFailure = {});

    void run(bool replayed);
    void mainLoop(bool replayed);
    void stop();

   private:
    float inputFps = 0;
    float outputFps = 0;
    Node::Output* output{nullptr};
    MessageQueue* outputQueue{nullptr};
    Convert convert;
    std::shared_ptr<spdlog::async_logger> logger;
    std::function<void()> onFailure;
    WorkerScope worker;
};

}  // namespace gate
}  // namespace dai
