#include "FpsRegulator.hpp"

#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/SyncedOutput.hpp"

namespace dai {
namespace gate {

#ifdef ENALBE_DEBUG
    #define DEBUG(...) fprintf(stderr, ##__VA_ARGS__)
#else
    #define DEBUG(...)
#endif

FpsRegulator::FpsRegulator(float inputFps, float outputFps, Node::Output* output, bool lossless, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), output(output), lossless(lossless), logger(logger) {}

FpsRegulator::FpsRegulator(float inputFps, float outputFps, MessageQueue* output, bool lossless, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), outputQueue(output), lossless(lossless), logger(logger) {}

void FpsRegulator::run() {
    mainThread = std::thread([this]() {
        try {
            mainLoop();
        } catch(const MessageQueue::QueueException&) {
            inQueue.close();
        }
    });
}

void FpsRegulator::mainLoop() {
    uint32_t frameCount = 0;
    constexpr auto GRANULARITY = 1000;
    std::array<bool, GRANULARITY> frameKeepArray{false};
    float keepInterval = (float)inputFps / (float)outputFps;
    float nextKeepFrame = 0.0f;
    uint32_t keptFrames = 0;
    auto targetKeepFrames = keepInterval * GRANULARITY;
    for(uint32_t i = 0; i < GRANULARITY; ++i) {
        if(i >= nextKeepFrame) {
            frameKeepArray[i] = true;
            nextKeepFrame += keepInterval;
            keptFrames++;
        }
    }
    while(isAlive) {
        std::shared_ptr<dai::ADatatype> msg = inQueue.get();
        if(msg == nullptr) {
            logger->error("Got null for FpsRegulator input message. Skipping this one.");
            continue;
        }
        if(frameKeepArray[frameCount % GRANULARITY]) {
            DAI_CHECK_IN(output != nullptr || outputQueue != nullptr);
            if(lossless) {
                output != nullptr ? output->send(msg) : outputQueue->send(msg);
            } else {
                output != nullptr ? trySendSyncedOutput(*output, msg) : outputQueue->trySend(msg);
            }
        }
        frameCount++;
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
