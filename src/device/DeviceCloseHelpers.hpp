#pragma once

#include <exception>
#include <mutex>
#include <thread>
#include <utility>

namespace dai {
namespace detail {

template <typename F>
class ScopeExit {
   public:
    explicit ScopeExit(F f) : fn(std::move(f)) {}
    ScopeExit(const ScopeExit&) = delete;
    ScopeExit& operator=(const ScopeExit&) = delete;
    ScopeExit(ScopeExit&&) = delete;
    ScopeExit& operator=(ScopeExit&&) = delete;
    ~ScopeExit() noexcept {
        try {
            fn();
        } catch(...) {  // NOLINT(bugprone-empty-catch): nothing may leave a destructor
        }
    }

   private:
    F fn;
};

class TeardownErrors {
   public:
    template <typename F>
    void run(F&& step) noexcept {
        try {
            std::forward<F>(step)();
        } catch(...) {
            if(!first) first = std::current_exception();
        }
    }

    template <typename F, typename Log>
    static void runBestEffort(F&& step, Log&& log) noexcept {
        try {
            std::forward<F>(step)();
        } catch(const std::exception& ex) {
            logNoexcept(std::forward<Log>(log), ex.what());
        } catch(...) {
            logNoexcept(std::forward<Log>(log), "unknown exception");
        }
    }

    void join(std::thread& t) noexcept {
        if(!t.joinable() || t.get_id() == std::this_thread::get_id()) {
            return;
        }
        run([&t]() { t.join(); });
    }

    void rethrow() {
        if(first) std::rethrow_exception(std::exchange(first, nullptr));
    }

   private:
    template <typename Log>
    static void logNoexcept(Log&& log, const char* what) noexcept {
        try {
            std::forward<Log>(log)(what);
        } catch(...) {  // NOLINT(bugprone-empty-catch): a failed log must not turn a best effort step into a failure
        }
    }

    std::exception_ptr first;
};

template <typename CloseImpl, typename Finish>
void closeOnce(std::mutex& mtx, bool& closed, CloseImpl&& closeImpl, Finish&& finish) {
    std::lock_guard<std::mutex> lock(mtx);
    if(closed) return;
    ScopeExit markClosed([&closed]() { closed = true; });  // Declared first, so it runs last
    ScopeExit finishGuard([&finish]() { std::forward<Finish>(finish)(); });
    std::forward<CloseImpl>(closeImpl)();
}

template <typename Close, typename Log>
void closeNoexcept(Close&& close, Log&& log) noexcept {
    try {
        try {
            std::forward<Close>(close)();
        } catch(const std::exception& ex) {
            std::forward<Log>(log)(ex.what());
        } catch(...) {
            std::forward<Log>(log)("unknown exception");
        }
    } catch(...) {  // NOLINT(bugprone-empty-catch): logging failed as well, and nothing may leave a destructor
    }
}

}  // namespace detail
}  // namespace dai
