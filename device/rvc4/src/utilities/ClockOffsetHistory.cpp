#include "ClockOffsetHistory.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <utility>

namespace {

constexpr std::chrono::seconds HISTORY_LENGTH{1};
constexpr double MAX_SLEW_RATE = 0.125;

double slewRate(const ClockOffsetSample& before, const ClockOffsetSample& after) {
    return std::chrono::duration<double>(after.offset - before.offset) / std::chrono::duration<double>(after.reference - before.reference);
}

}  // namespace

ClockOffsetHistory::ClockOffsetHistory(std::function<ClockOffsetSample()> measureNow) : measureNow(std::move(measureNow)) {}

std::chrono::nanoseconds ClockOffsetHistory::offsetAt(std::chrono::nanoseconds reference) {
    std::lock_guard<std::mutex> lock(mtx);
    if(samples.empty() || samples.back().reference < reference) {
        samples.push_back(measureNow());
        while(samples.size() > 2 && samples[1].reference < samples.back().reference - HISTORY_LENGTH) samples.pop_front();
    }

    const auto after = std::lower_bound(
        samples.begin(), samples.end(), reference, [](const ClockOffsetSample& sample, std::chrono::nanoseconds time) { return sample.reference < time; });
    if(after == samples.end()) return samples.back().offset;
    if(after == samples.begin()) return after->offset;

    const auto before = std::prev(after);
    const double rate = slewRate(*before, *after);
    const bool clockWasSet = std::abs(rate) > MAX_SLEW_RATE;
    if(clockWasSet) return after->offset;
    return after->offset - std::chrono::nanoseconds(std::llround(rate * static_cast<double>((after->reference - reference).count())));
}
