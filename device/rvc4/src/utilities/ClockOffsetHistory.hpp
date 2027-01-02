#pragma once

#include <chrono>
#include <deque>
#include <functional>
#include <mutex>

struct ClockOffsetSample {
    std::chrono::nanoseconds reference;
    std::chrono::nanoseconds offset;
};

class ClockOffsetHistory {
   public:
    explicit ClockOffsetHistory(std::function<ClockOffsetSample()> measureNow);

    std::chrono::nanoseconds offsetAt(std::chrono::nanoseconds reference);

   private:
    std::function<ClockOffsetSample()> measureNow;
    std::mutex mtx;
    std::deque<ClockOffsetSample> samples;
};
