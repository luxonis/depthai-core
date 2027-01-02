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

#ifdef __APPLE__
inline const std::uint64_t libraryLoadProcessId = currentProcessId();
#endif

inline bool isMacOSForkChild() {
#ifdef __APPLE__
    return libraryLoadProcessId != 0 && currentProcessId() != libraryLoadProcessId;
#else
    return false;
#endif
}

template <typename T>
T& processLocal() {  // one T per process: a fork child makes its own and leaks the inherited one (library sources only)
    struct State {
        std::uint64_t processId = currentProcessId();
        T value;
    };
    struct Holder {
        Holder() : current(new State()) {}  // T's own statics (curl, OpenSSL) finish first, so they outlive ~Holder
        ~Holder() {
            auto* state = current.load();
            if(state != nullptr && state->processId == currentProcessId()) delete state;  // an inherited T would wait for the parent's threads
        }
        std::atomic<State*> current;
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
