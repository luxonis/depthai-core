#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>

namespace dai {
namespace gate {

class FrameRateSlots {  // Output periods follow the device clock: synced cameras keep the same moments, also after one lost a frame
   public:
    FrameRateSlots(double inputFps, double outputFps) : inputFps(inputFps), outputFps(outputFps) {}

    bool keep(std::chrono::nanoseconds timestamp) {
        repeats = timestamp == lastTimestamp ? repeats + 1 : 0;  // Frames without own timestamps are counted
        lastTimestamp = timestamp;
        const double seconds = std::chrono::duration<double>(timestamp).count() + (repeats + 0.5) / inputFps;
        const auto slot = static_cast<int64_t>(std::floor(seconds * outputFps));
        if(slot == lastSlot) return false;
        lastSlot = slot;
        return true;
    }

   private:
    double inputFps;
    double outputFps;
    int64_t repeats = 0;
    std::optional<std::chrono::nanoseconds> lastTimestamp;
    std::optional<int64_t> lastSlot;
};

}  // namespace gate
}  // namespace dai
