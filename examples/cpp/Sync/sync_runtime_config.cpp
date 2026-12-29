// Change the sync threshold of a Sync node while the pipeline runs.
//
// Every few seconds the example sends a SyncConfig with the next threshold to sync->inputConfig,
// and prints how many groups the node sent and how far apart their messages were.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <iomanip>
#include <iostream>

#include "depthai/depthai.hpp"

namespace {
std::atomic<bool> quitEvent(false);

void signalHandler(int) {
    quitEvent = true;
}

double toMs(std::chrono::nanoseconds value) {
    return std::chrono::duration<double, std::milli>(value).count();
}
}  // namespace

int main() {
    using namespace std::chrono;
    signal(SIGTERM, signalHandler);
    signal(SIGINT, signalHandler);

    const std::array<nanoseconds, 3> thresholds{milliseconds(10), milliseconds(1), milliseconds(33)};
    const auto switchPeriod = seconds(3);
    // Nothing acknowledges a config: the groups that come out right after it is sent can still be synchronized with the
    // previous threshold (they were already in the queues, or the config had not reached the node yet). The statistics
    // skip the groups of this time, so they describe the groups after a threshold request, and a late one can remain.
    const auto settleTime = milliseconds(500);

    dai::Pipeline pipeline;
    auto left = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_B);
    auto right = pipeline.create<dai::node::Camera>()->build(dai::CameraBoardSocket::CAM_C);

    auto sync = pipeline.create<dai::node::Sync>();  // Runs on the device; sync->setRunOnHost(true) runs it on the host
    sync->setSyncThreshold(thresholds[0]);           // Value at the start
    left->requestOutput(std::make_pair(640, 400))->link(sync->inputs["left"]);
    right->requestOutput(std::make_pair(640, 400))->link(sync->inputs["right"]);

    auto configQueue = sync->inputConfig.createInputQueue();
    auto outQueue = sync->out.createOutputQueue(4, false);
    pipeline.start();

    size_t thresholdIndex = 0;
    auto periodStart = steady_clock::now();  // When the current threshold was set
    int groups = 0;
    nanoseconds largestSpread{0};
    while(pipeline.isRunning() && !quitEvent) {
        // A timeout, so that the example also switches the threshold when no group comes out
        bool timedOut = false;
        auto messageGroup = outQueue->get<dai::MessageGroup>(milliseconds(100), timedOut);
        const auto now = steady_clock::now();
        if(messageGroup != nullptr && now - periodStart >= settleTime) {
            auto leftFrame = messageGroup->get<dai::ImgFrame>("left");
            auto rightFrame = messageGroup->get<dai::ImgFrame>("right");
            const auto spread = duration_cast<nanoseconds>(leftFrame->getTimestamp() - rightFrame->getTimestamp());
            largestSpread = std::max(largestSpread, abs(spread));
            ++groups;
        }

        if(now - periodStart < switchPeriod) continue;
        const double elapsedS = duration<double>(now - periodStart - settleTime).count();
        std::cout << std::fixed << std::setprecision(0) << "After requesting threshold " << toMs(thresholds[thresholdIndex]) << " ms: " << std::setprecision(1)
                  << groups / elapsedS << " groups/s, largest spread in a group " << std::setprecision(3) << toMs(largestSpread) << " ms" << std::endl;

        thresholdIndex = (thresholdIndex + 1) % thresholds.size();
        auto config = std::make_shared<dai::SyncConfig>();
        config->setSyncThreshold(thresholds[thresholdIndex]);  // The sync attempts are not set: the node keeps its value
        configQueue->send(config);

        periodStart = now;
        groups = 0;
        largestSpread = nanoseconds{0};
    }

    pipeline.stop();
    pipeline.wait();
    return 0;
}
