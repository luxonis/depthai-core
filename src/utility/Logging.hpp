#pragma once

#ifdef RVC2_FW

    #include <spdlog/spdlog.h>

namespace dai {

namespace logger = spdlog;

}  // namespace dai

#else

    #include <spdlog/fmt/std.h>
    #include <spdlog/sinks/stdout_color_sinks.h>
    #include <spdlog/spdlog.h>

    #include <atomic>
    #include <condition_variable>
    #include <depthai/log/LogConstants.hpp>
    #include <depthai/log/LogLevel.hpp>
    #include <functional>
    #include <map>
    #include <memory>
    #include <mutex>
    #include <string>

namespace dai {

LogLevel spdlogLevelToLogLevel(spdlog::level::level_enum level, LogLevel defaultValue = LogLevel::OFF);
spdlog::level::level_enum logLevelToSpdlogLevel(LogLevel level, spdlog::level::level_enum defaultValue = spdlog::level::off);

class LogCallbackSink : public spdlog::sinks::sink {
   public:
    using Callback = std::function<void(const spdlog::details::log_msg&)>;

    int addCallback(Callback callback);
    bool removeCallback(int id);

    void resetInForkChild();

    void log(const spdlog::details::log_msg& msg) override;
    void flush() override {}
    void set_pattern(const std::string&) override {}
    void set_formatter(std::unique_ptr<spdlog::formatter>) override {}

   private:
    struct Entry {
        Callback callback;
        int calls = 0;
        bool removed = false;
    };
    std::mutex mtx;
    std::condition_variable callEnded;
    std::atomic<size_t> callbackCount{0};
    int nextId = 0;
    std::map<int, std::shared_ptr<Entry> > callbacks;
};

class Logging {
    Logging();
    ~Logging() {}

   public:
    static Logging& getInstance() {
        static auto* logging = new Logging();
        return *logging;
    }
    Logging(Logging const&) = delete;
    void operator=(Logging const&) = delete;

    std::shared_ptr<LogCallbackSink> callbackSink = std::make_shared<LogCallbackSink>();
    spdlog::logger logger;
    static spdlog::level::level_enum parseLevel(std::string lvl);
};

namespace logger {

inline spdlog::level::level_enum get_level() {
    return Logging::getInstance().logger.level();
}

template <typename... Args>
inline void log(spdlog::source_loc source, spdlog::level::level_enum lvl, spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.log(source, lvl, fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void log(spdlog::level::level_enum lvl, spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.log(spdlog::source_loc{}, lvl, fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void trace(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.trace(fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void debug(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.debug(fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void info(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.info(fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void warn(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.warn(fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void error(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.error(fmt, std::forward<Args>(args)...);
}

template <typename... Args>
inline void critical(spdlog::format_string_t<Args...> fmt, Args&&... args) {
    Logging::getInstance().logger.critical(fmt, std::forward<Args>(args)...);
}

template <typename T>
inline void log(spdlog::source_loc source, spdlog::level::level_enum lvl, const T& msg) {
    Logging::getInstance().logger.log(source, lvl, msg);
}

template <typename T>
inline void log(spdlog::level::level_enum lvl, const T& msg) {
    Logging::getInstance().logger.log(lvl, msg);
}

template <typename T>
inline void trace(const T& msg) {
    Logging::getInstance().logger.trace(msg);
}

template <typename T>
inline void debug(const T& msg) {
    Logging::getInstance().logger.debug(msg);
}

template <typename T>
inline void info(const T& msg) {
    Logging::getInstance().logger.info(msg);
}

template <typename T>
inline void warn(const T& msg) {
    Logging::getInstance().logger.warn(msg);
}

template <typename T>
inline void error(const T& msg) {
    Logging::getInstance().logger.error(msg);
}

template <typename T>
inline void critical(const T& msg) {
    Logging::getInstance().logger.critical(msg);
}

}  // namespace logger

}  // namespace dai

#endif
