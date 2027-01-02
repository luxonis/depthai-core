#include "depthai/log/LogCallback.hpp"

#include <chrono>

#include "utility/Logging.hpp"

namespace dai {

int addLogCallback(const std::function<void(LogMessage)>& callback) {
    return Logging::getInstance().callbackSink->addCallback([callback](const spdlog::details::log_msg& msg) {
        using namespace std::chrono;
        LogMessage message;
        message.nodeIdName = std::string(msg.logger_name.data(), msg.logger_name.size());
        message.level = spdlogLevelToLogLevel(msg.level);
        auto sinceEpoch = msg.time.time_since_epoch();
        auto sec = duration_cast<seconds>(sinceEpoch);
        message.time.sec = sec.count();
        message.time.nsec = duration_cast<nanoseconds>(sinceEpoch - sec).count();
        message.colorRangeStart = msg.color_range_start;
        message.colorRangeEnd = msg.color_range_end;
        message.payload = std::string(msg.payload.data(), msg.payload.size());
        callback(std::move(message));
    });
}

bool removeLogCallback(int callbackId) {
    return Logging::getInstance().callbackSink->removeCallback(callbackId);
}

}  // namespace dai
