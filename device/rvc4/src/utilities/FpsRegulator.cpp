#include "FpsRegulator.hpp"

#include <chrono>
#include <cmath>

#include "depthai/pipeline/datatype/ADatatype.hpp"
#include "depthai/pipeline/datatype/Buffer.hpp"
#include "utilities/ErrorMacros.hpp"

namespace dai {
namespace gate {

namespace {
constexpr int64_t NS_PER_MILLI_HZ_PERIOD = 1000000000000;  // a period in ns = this / a rate in mHz

int64_t frameIndex(int64_t timeNs, int64_t milliFps) {  // the nearest frame of the rate's grid, counted from the clock's zero
    return timeNs / NS_PER_MILLI_HZ_PERIOD * milliFps + (timeNs % NS_PER_MILLI_HZ_PERIOD * milliFps + NS_PER_MILLI_HZ_PERIOD / 2) / NS_PER_MILLI_HZ_PERIOD;
}
}  // namespace

#ifdef ENALBE_DEBUG
    #define DEBUG(...) fprintf(stderr, ##__VA_ARGS__)
#else
    #define DEBUG(...)
#endif

FpsRegulator::FpsRegulator(float inputFps, float outputFps, Node::Output* output, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), output(output), logger(logger) {}

FpsRegulator::FpsRegulator(float inputFps, float outputFps, MessageQueue* output, std::shared_ptr<spdlog::async_logger> logger)
    : inputFps(inputFps), outputFps(outputFps), outputQueue(output), logger(logger) {}

void FpsRegulator::run() {
    mainThread = std::thread(&FpsRegulator::mainLoop, this);
}

void FpsRegulator::mainLoop() {
    const int64_t inRate = std::llround(inputFps * 100.0f) * 10;  // mHz in 0.01 fps steps: a measured fsync rate is the same on every device
    const int64_t outRate = std::llround(outputFps * 1000.0f);
    int64_t lastSlot = -1;
    while(isAlive) {
        std::shared_ptr<dai::ADatatype> msg = inQueue.get();
        if(msg == nullptr) {
            logger->error("Got null for FpsRegulator input message. Skipping this one.");
            continue;
        }
        const auto frame = std::dynamic_pointer_cast<Buffer>(msg);
        const int64_t timeNs = frame != nullptr ? std::chrono::duration_cast<std::chrono::nanoseconds>(frame->getTimestamp().time_since_epoch()).count() : 0;
        if(timeNs != 0) {  // a frame without a timestamp passes
            // The output frame the capture falls in: each keeps its first capture
            const int64_t slot = frameIndex(timeNs, inRate) * outRate / inRate;
            if(slot == lastSlot) continue;
            lastSlot = slot;
        }
        if(output != nullptr) {
            output->send(msg);
        } else if(outputQueue != nullptr) {
            outputQueue->send(msg);
        } else {
            DAI_CHECK_IN(false);
        }
    }
}

void FpsRegulator::stop() {
    isAlive = false;
    if(mainThread.joinable()) {
        mainThread.join();
    }
}

}  // namespace gate
}  // namespace dai
