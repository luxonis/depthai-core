#pragma once

#include <atomic>
#include <cstdint>

#ifdef _WIN32
    #include <process.h>
#else
    #include <unistd.h>
#endif

namespace dai::utility {

inline std::uint64_t currentProcessId() {
#ifdef _WIN32
    return static_cast<std::uint64_t>(_getpid());
#else
    return static_cast<std::uint64_t>(getpid());
#endif
}

// One T per process, made on first use. fork() copies T but not its threads, so a child makes its own and leaks the
// inherited one, whose destructor would wait for the parent's threads. Call it from library sources only: each binary
// that instantiates it gets its own copy.
template <typename T>
T& processLocal() {
    struct State {
        std::uint64_t processId = currentProcessId();
        T value;
    };
    struct Holder {
        ~Holder() {
            auto* state = current.load();
            if(state != nullptr && state->processId == currentProcessId()) delete state;
        }
        std::atomic<State*> current{nullptr};
    };
    static Holder holder;
    while(true) {
        auto* state = holder.current.load(std::memory_order_acquire);
        if(state != nullptr && state->processId == currentProcessId()) return state->value;
        auto* own = new State();
        if(holder.current.compare_exchange_strong(state, own, std::memory_order_acq_rel, std::memory_order_acquire)) return own->value;
        delete own;
    }
}

}  // namespace dai::utility
