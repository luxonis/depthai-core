#include "depthai/pipeline/datatype/RecordControl.hpp"

#include <algorithm>
#include <limits>

namespace dai {

RecordControl::~RecordControl() = default;

std::shared_ptr<RecordControl> RecordControl::start() {
    auto message = std::make_shared<RecordControl>();
    message->command = Command::START;
    message->maxFrames = -1;
    message->maxDurationMs = -1;
    message->maxSizeKb = -1;
    return message;
}

std::shared_ptr<RecordControl> RecordControl::start(std::int32_t maxFrames, std::chrono::milliseconds maxDuration) {
    auto message = start();
    message->maxFrames = maxFrames;
    const auto milliseconds =
        std::clamp<std::chrono::milliseconds::rep>(maxDuration.count(), std::numeric_limits<std::int32_t>::min(), std::numeric_limits<std::int32_t>::max());
    message->maxDurationMs = static_cast<std::int32_t>(milliseconds);
    return message;
}

std::shared_ptr<RecordControl> RecordControl::start(std::int32_t maxFrames, std::chrono::milliseconds maxDuration, std::int32_t maxSizeKb) {
    auto message = start(maxFrames, maxDuration);
    message->maxSizeKb = maxSizeKb;
    return message;
}

std::shared_ptr<RecordControl> RecordControl::stop() {
    auto message = std::make_shared<RecordControl>();
    message->command = Command::STOP;
    message->maxFrames = -1;
    message->maxDurationMs = -1;
    message->maxSizeKb = -1;
    return message;
}

}  // namespace dai
