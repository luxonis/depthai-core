#include "Logging.hpp"

#include <new>

#if defined(__unix__) || defined(__APPLE__)
    #include <pthread.h>
#endif

#include "Environment.hpp"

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

namespace {
thread_local const void* runningLogCallback = nullptr;
}  // namespace

int LogCallbackSink::addCallback(Callback callback) {
    auto entry = std::make_shared<Entry>();
    entry->callback = std::move(callback);
    std::unique_lock<std::mutex> l(mtx);
    int id = nextId++;
    callbacks[id] = std::move(entry);
    callbackCount = callbacks.size();
    return id;
}

bool LogCallbackSink::removeCallback(int id) {
    std::shared_ptr<Entry> entry;
    std::unique_lock<std::mutex> l(mtx);
    auto it = callbacks.find(id);
    if(it == callbacks.end()) return false;
    entry = std::move(it->second);
    callbacks.erase(it);
    callbackCount = callbacks.size();
    entry->removed = true;
    int callsOnThisThread = runningLogCallback == entry.get() ? 1 : 0;  // A callback can remove itself
    callEnded.wait(l, [&]() { return entry->calls == callsOnThisThread; });
    return true;
}

void LogCallbackSink::resetInForkChild() {  // The threads that were in a callback do not exist in the child
    new(&mtx) std::mutex();
    new(&callEnded) std::condition_variable();
    for(auto& kv : callbacks) kv.second->calls = 0;
}

#if defined(__unix__) || defined(__APPLE__)
[[maybe_unused]] static const int logCallbackForkHandlers = pthread_atfork(  // Not locked in prepare: the Resources prepare handler joins threads that log
    nullptr,
    nullptr,
    [] { Logging::getInstance().callbackSink->resetInForkChild(); });
#endif

void LogCallbackSink::log(const spdlog::details::log_msg& msg) {
    if(runningLogCallback) return;  // A log call inside a callback must not call the callbacks again
    if(callbackCount == 0) return;  // Without a callback, a printed message does not take the lock

    std::vector<std::shared_ptr<Entry>> snapshot;
    {
        std::unique_lock<std::mutex> l(mtx);
        if(callbacks.empty()) return;
        snapshot.reserve(callbacks.size());
        for(const auto& kv : callbacks) snapshot.push_back(kv.second);
    }

    for(const auto& entry : snapshot) {
        {
            std::unique_lock<std::mutex> l(mtx);
            if(entry->removed) continue;
            entry->calls++;
        }
        runningLogCallback = entry.get();
        try {
            if(entry->callback) entry->callback(msg);
        } catch(...) {
        }
        runningLogCallback = nullptr;
        {
            std::unique_lock<std::mutex> l(mtx);
            entry->calls--;
        }
        callEnded.notify_all();
    }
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
