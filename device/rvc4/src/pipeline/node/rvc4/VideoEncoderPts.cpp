#include "VideoEncoderPts.hpp"

#include <algorithm>
#include <cmath>

namespace dai {
namespace gate {

namespace {

constexpr double DEFAULT_FRAME_RATE = 30.0;
constexpr double MAX_STEP_NS = 3600.0 * 1e9;

bool isSet(const Timestamp& timestamp) {
    return timestamp.sec != 0 || timestamp.nsec != 0;
}

std::optional<std::uint64_t> realStepNs(const Timestamp& previous, const Timestamp& current) {
    if(!isSet(previous) || !isSet(current)) {
        return std::nullopt;
    }
    const double secondsPartNs = (static_cast<double>(current.sec) - static_cast<double>(previous.sec)) * 1e9;
    const double nanosecondsPartNs = static_cast<double>(current.nsec) - static_cast<double>(previous.nsec);
    const double stepNs = secondsPartNs + nanosecondsPartNs;
    if(stepNs < 1.0 || stepNs > MAX_STEP_NS) {
        return std::nullopt;
    }
    return static_cast<std::uint64_t>(stepNs);
}

std::uint64_t frameIntervalNsOf(double frameRate) {
    return static_cast<std::uint64_t>(std::llround(std::clamp(1e9 / frameRate, 1.0, MAX_STEP_NS)));
}

}  // namespace

VideoEncoderPts::VideoEncoderPts(float requestedFrameRate)
    : frameRate(isValidFrameRate(requestedFrameRate) ? static_cast<double>(requestedFrameRate) : DEFAULT_FRAME_RATE),
      frameIntervalNs(frameIntervalNsOf(frameRate)) {}

bool VideoEncoderPts::isValidFrameRate(float frameRate) {
    return std::isfinite(frameRate) && frameRate > 0.0f;
}

double VideoEncoderPts::getFrameRate() const {
    return frameRate;
}

std::uint64_t VideoEncoderPts::next(const Buffer& frame) {
    const std::uint64_t ptsNs = lastPtsNs.has_value() ? *lastPtsNs + realStepNs(lastTsDevice, frame.tsDevice).value_or(frameIntervalNs) : 0;
    lastPtsNs = ptsNs;
    lastTsDevice = frame.tsDevice;
    return ptsNs;
}

std::uint64_t VideoEncoderPts::getFrameIntervalNs() const {
    return frameIntervalNs;
}

}  // namespace gate
}  // namespace dai
