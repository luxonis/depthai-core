#include "FastCvUtils.hpp"

#include <atomic>
#include <mutex>

std::mutex fcvRunMutex;
std::atomic<bool> fcvInitialized = false;

void fcvInit(fcvOperationMode operMode) {
    bool prevInitialized = fcvInitialized.exchange(true);
    if(!prevInitialized) {
        int setOperMode = fcvSetOperationMode(operMode);  // Calling fcvSetOperationMode before SNPEBuilder::build() makes build() SIGSEGV
    }
}

std::lock_guard<std::mutex> getFcvLock() {
    return std::lock_guard<std::mutex>(fcvRunMutex);
}
