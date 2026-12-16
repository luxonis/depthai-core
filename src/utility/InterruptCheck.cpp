#include "utility/InterruptCheck.hpp"

#include <utility>

namespace dai {
namespace utility {

namespace {
thread_local std::function<void()> currentCheck;
}

ScopedInterruptCheck::ScopedInterruptCheck(std::function<void()> check) : previous(std::exchange(currentCheck, std::move(check))) {}

ScopedInterruptCheck::~ScopedInterruptCheck() {
    currentCheck = std::move(previous);
}

void checkInterrupt() {
    if(currentCheck) currentCheck();
}

}  // namespace utility
}  // namespace dai
