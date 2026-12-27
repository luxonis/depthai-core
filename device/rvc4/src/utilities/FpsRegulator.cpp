#include "FpsRegulator.hpp"

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/FrameRateSlots.hpp"

namespace dai {
namespace gate {

#ifdef ENALBE_DEBUG
    #define DEBUG(...) fprintf(stderr, ##__VA_ARGS__)
#else
    #define DEBUG(...)
#endif

FpsRegulator::FpsRegulator(float inputFps, float outputFps, Node::Output* output, Convert convert, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), output(output), convert(std::move(convert)), logger(logger) {}

FpsRegulator::FpsRegulator(float inputFps, float outputFps, MessageQueue* output, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), outputQueue(output), logger(logger) {}

void FpsRegulator::run(bool replayed) {
    mainThread = std::thread([this, replayed]() {
        try {
            mainLoop(replayed);
        } catch(const MessageQueue::QueueException&) {
            inQueue.close();
        }
    });
}

void FpsRegulator::mainLoop(bool replayed) {
    FrameRateSlots slots(inputFps, outputFps);
    while(isAlive) {
        auto msg = inQueue.get<dai::ImgFrame>();
        if(msg == nullptr) {
            logger->error("Got null for FpsRegulator input message. Skipping this one.");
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
                DAI_CHECK_IN(false);
            }
        }
    }
}

void FpsRegulator::stop() {
    isAlive = false;
    inQueue.close();
    if(mainThread.joinable()) {
        mainThread.join();
    }
}

}  // namespace gate
}  // namespace dai
