#pragma once

#include <functional>

namespace dai {
namespace utility {

class ScopedInterruptCheck {  // A binding cancels long host work on its own thread (Ctrl+C in Python): the check throws
   public:
    explicit ScopedInterruptCheck(std::function<void()> check);
    ~ScopedInterruptCheck();
    ScopedInterruptCheck(const ScopedInterruptCheck&) = delete;
    ScopedInterruptCheck& operator=(const ScopedInterruptCheck&) = delete;

   private:
    std::function<void()> previous;
};

void checkInterrupt();  // Long loops call it between steps

}  // namespace utility
}  // namespace dai
