#pragma once

namespace dai {
class AsyncStopScope {
   public:
    AsyncStopScope() {
        ++depth();
    }
    ~AsyncStopScope() {
        --depth();
    }
    AsyncStopScope(const AsyncStopScope&) = delete;
    AsyncStopScope& operator=(const AsyncStopScope&) = delete;
    AsyncStopScope(AsyncStopScope&&) = delete;
    AsyncStopScope& operator=(AsyncStopScope&&) = delete;

    static bool active() {
        return depth() > 0;
    }

   private:
    static int& depth() {
        thread_local int value = 0;
        return value;
    }
};
}  // namespace dai
