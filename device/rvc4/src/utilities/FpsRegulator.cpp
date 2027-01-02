#include "FpsRegulator.hpp"

#include <stdexcept>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utilities/FrameRateSlots.hpp"

namespace dai {
namespace gate {

FpsRegulator::FpsRegulator(
    float inputFps, float outputFps, Node::Output* output, Convert convert, std::shared_ptr<spdlog::async_logger> logger, std::function<void()> onFailure)
    : inputFps(inputFps),
      outputFps(outputFps),
      output(output),
      convert(std::move(convert)),
      logger(std::move(logger)),
      onFailure(std::move(onFailure)),
      worker([this]() { inQueue.close(); },
             [this](const std::exception& e) {
                 if(this->logger) {
                     this->logger->error("FpsRegulator encountered an error: {}", e.what());
                 }
                 if(this->onFailure) {
                     this->onFailure();
                 }
             }) {}

FpsRegulator::FpsRegulator(float inputFps, float outputFps, MessageQueue* output, std::shared_ptr<spdlog::async_logger> logger, std::function<void()> onFailure)
    : inputFps(inputFps),
      outputFps(outputFps),
      outputQueue(output),
      logger(std::move(logger)),
      onFailure(std::move(onFailure)),
      worker([this]() { inQueue.close(); },
             [this](const std::exception& e) {
                 if(this->logger) {
                     this->logger->error("FpsRegulator encountered an error: {}", e.what());
                 }
                 if(this->onFailure) {
                     this->onFailure();
                 }
             }) {}

void FpsRegulator::run(bool replayed) {
    worker.spawn([this, replayed]() { mainLoop(replayed); });
}

void FpsRegulator::mainLoop(bool replayed) {
    FrameRateSlots slots(inputFps, outputFps);
    while(!worker.isCancelled()) {
        auto msg = inQueue.get<dai::ImgFrame>();
        if(msg == nullptr) {
            if(logger) {
                logger->error("Got null for FpsRegulator input message. Skipping this one.");
            }
            continue;
        }
        const auto time =
            replayed ? std::chrono::nanoseconds(0) : msg->getTimestampDevice().time_since_epoch();  // A replay can play at another FPS than recorded
        if(slots.keep(time)) {
            if(output != nullptr) {
                output->send(convert(msg));
            } else if(outputQueue != nullptr) {
                outputQueue->send(msg);
            } else {
                throw std::runtime_error("FpsRegulator has no output configured");
            }
        }
    }
}

void FpsRegulator::stop() {
    worker.cancel();
    worker.join();
}

}  // namespace gate
}  // namespace dai
