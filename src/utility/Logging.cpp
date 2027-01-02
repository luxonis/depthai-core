#include "Logging.hpp"

#include <new>

#if defined(__unix__) || defined(__APPLE__)
    #include <pthread.h>
#endif

#include "Environment.hpp"
#include "spdlog/details/console_globals.h"

namespace dai {

LogLevel spdlogLevelToLogLevel(spdlog::level::level_enum level, LogLevel defaultValue) {
    switch(level) {
        case spdlog::level::trace:
            return LogLevel::TRACE;
        case spdlog::level::debug:
            return LogLevel::DEBUG;
        case spdlog::level::info:
            return LogLevel::INFO;
        case spdlog::level::warn:
            return LogLevel::WARN;
        case spdlog::level::err:
            return LogLevel::ERR;
        case spdlog::level::critical:
            return LogLevel::CRITICAL;
        case spdlog::level::off:
            return LogLevel::OFF;
        case spdlog::level::n_levels:
        default:
            return defaultValue;
    }
}

spdlog::level::level_enum logLevelToSpdlogLevel(LogLevel level, spdlog::level::level_enum defaultValue) {
    switch(level) {
        case LogLevel::TRACE:
            return spdlog::level::trace;
        case LogLevel::DEBUG:
            return spdlog::level::debug;
        case LogLevel::INFO:
            return spdlog::level::info;
        case LogLevel::WARN:
            return spdlog::level::warn;
        case LogLevel::ERR:
            return spdlog::level::err;
        case LogLevel::CRITICAL:
            return spdlog::level::critical;
        case LogLevel::OFF:
            return spdlog::level::off;
        default:
            return defaultValue;
    }
}

int LogCallbackSink::addCallback(Callback callback) {
    return callbacks.add(std::move(callback));
}

bool LogCallbackSink::removeCallback(int id) {
    return callbacks.remove(id);
}

void LogCallbackSink::resetInForkChild() {
    callbacks.resetInForkChild();
}

#if defined(__unix__) || defined(__APPLE__)
[[maybe_unused]] static const int logCallbackForkHandlers = pthread_atfork(nullptr, nullptr, [] {
    new(&spdlog::details::console_mutex::mutex()) std::mutex();  // not locked in prepare: a stdout write blocked on a full pipe would stall fork()
    Logging::getInstance().callbackSink->resetInForkChild();
});
#endif

void LogCallbackSink::log(const spdlog::details::log_msg& msg) {
    if(decltype(callbacks)::callingOnThisThread()) return;
    callbacks.forEach([&](const Callback& callback) {
        try {
            callback(msg);
        } catch(...) {
        }
    });
}

Logging::Logging() : logger("depthai", {callbackSink, std::make_shared<spdlog::sinks::stdout_color_sink_mt>()}) {
    auto level = spdlog::level::warn;
    logger.set_level(level);  // Before the env reads, so their logs do not spam the console
    auto envLevel = utility::getEnvAs<std::string>("DEPTHAI_LEVEL", "", logger);
    if(!envLevel.empty()) {
        level = parseLevel(envLevel);
    }

    logger.set_level(level);

    auto debugStr = utility::getEnvAs<std::string>("DEPTHAI_DEBUG", "", logger);
    if(!debugStr.empty()) {
        try {
            int debug{std::stoi(debugStr)};
            if(debug && (level > spdlog::level::debug)) {
                logger.set_level(spdlog::level::debug);
                logger.info("DEPTHAI_DEBUG enabled, lowered DEPTHAI_LEVEL to 'debug'");
            }
        } catch(const std::invalid_argument& e) {
            logger.warn("DEPTHAI_DEBUG value invalid: {}, should be a number (non-zero to enable)", e.what());
        }
    }
}

spdlog::level::level_enum Logging::parseLevel(std::string lvl) {
    std::transform(lvl.begin(), lvl.end(), lvl.begin(), [](char ch) { return static_cast<char>((ch >= 'A' && ch <= 'Z') ? ch + ('a' - 'A') : ch); });

    if(lvl == "trace") {
        return spdlog::level::trace;
    } else if(lvl == "debug") {
        return spdlog::level::debug;
    } else if(lvl == "info") {
        return spdlog::level::info;
    } else if(lvl == "warn") {
        return spdlog::level::warn;
    } else if(lvl == "error") {
        return spdlog::level::err;
    } else if(lvl == "off") {
        return spdlog::level::off;
    } else {
        throw std::invalid_argument(fmt::format("Cannot parse logging level: {}", lvl));
    }
}

}  // namespace dai
