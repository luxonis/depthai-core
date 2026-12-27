#include "FrameStart.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <numeric>
#include <utility>

namespace dai {
namespace gate {

namespace {
constexpr int64_t NS_PER_MILLIHZ_PERIOD = 1000000000000;  // period in ns = this / rate in mHz
constexpr int64_t PULSE_WAITER_LEAD_NS = 30000000;        // to the stream-on of a camera that waits for it, prepared
constexpr int64_t STREAM_GAP_NS = 40000000;               // a stream can lose frames after its first one: usually one, up to four seen at 120 fps
constexpr size_t CAMERA_BUFFERS = 4;                      // per output that the camera needs, the others can hold frames that wait
constexpr size_t MAX_SENT_FRAMES = 2;                     // for one that arrives: a callback of the camera has to be short
constexpr size_t MAX_SKIPS = 64;                          // more than the largest pool: a frame of another output of the camera can arrive later

int64_t gridSlotTime(int64_t slot, int64_t milliFps) {
    return slot / milliFps * NS_PER_MILLIHZ_PERIOD + (slot % milliFps * NS_PER_MILLIHZ_PERIOD + milliFps / 2) / milliFps;
}
}  // namespace

int64_t frameGridMilliFps(float fps) {
    const int64_t frameNs = std::lround(1.0 / fps * 1.0e9);  // the frame duration requested from CamX
    return (NS_PER_MILLIHZ_PERIOD + frameNs / 2) / frameNs;
}

int64_t gridBoundaryAtOrAfter(int64_t timeNs, int64_t milliFps) {
    const int64_t slot = (timeNs % NS_PER_MILLIHZ_PERIOD * milliFps + NS_PER_MILLIHZ_PERIOD - 1) / NS_PER_MILLIHZ_PERIOD;
    return gridSlotTime(timeNs / NS_PER_MILLIHZ_PERIOD * milliFps + slot, milliFps);
}

int64_t gridBoundaryNearest(int64_t timeNs, int64_t milliFps) {
    const int64_t slot = (timeNs % NS_PER_MILLIHZ_PERIOD * milliFps + NS_PER_MILLIHZ_PERIOD / 2) / NS_PER_MILLIHZ_PERIOD;
    return gridSlotTime(timeNs / NS_PER_MILLIHZ_PERIOD * milliFps + slot, milliFps);
}

int64_t commonGridMilliFps(const std::vector<int64_t>& rates) {
    int64_t common = 0;
    for(const int64_t rate : rates) common = std::gcd(common, rate);
    return common >= 1000 || rates.empty() ? common : *std::max_element(rates.begin(), rates.end());
}

int64_t streamOnBeforeNs(int64_t milliFps) {
    return 3 * NS_PER_MILLIHZ_PERIOD / milliFps;
}

FrameStart::FrameStart(Hooks hooks) : hooks(std::move(hooks)) {}

void FrameStart::addCamera(int cameraId, int64_t periodNs, bool fsync) {
    std::lock_guard<std::mutex> lock(mtx);
    auto& cam = cameras[cameraId];
    cam.periodNs = periodNs;
    cam.fsync = fsync;
}

void FrameStart::plan(int64_t firstFrameNs, uint32_t generation) {
    std::lock_guard<std::mutex> lock(mtx);
    plannedNs = firstFrameNs;
    syncGeneration = generation;
}

void FrameStart::waitForPulses(std::vector<PulseWaiter> waiters) {
    std::lock_guard<std::mutex> lock(mtx);
    pulseWaiters = std::move(waiters);
}

void FrameStart::startWithoutPulses() {
    std::lock_guard<std::mutex> lock(mtx);
    if(pulseWaiters.empty() || firstNs != 0) return;
    hooks.warn("Camera start: no frames from the cameras with hardware frame sync, starting the others");
    int64_t minMilliFps = std::numeric_limits<int64_t>::max();
    for(const auto& cam : pulseWaiters) minMilliFps = std::min(minMilliFps, cam.gridMilliFps);
    plannedNs = hooks.nowNs() + PULSE_WAITER_LEAD_NS + streamOnBeforeNs(minMilliFps);
    for(const auto& cam : pulseWaiters) cam.start(plannedNs);
    pulseWaiters.clear();
}

FrameStart::OwnStart FrameStart::ownStart() {
    int64_t minPeriodNs = std::numeric_limits<int64_t>::max();
    int64_t earliestNs = std::numeric_limits<int64_t>::max();  // can arrive later than the first frame of another camera
    int64_t lastNs = 0;
    int64_t steadyNs = 0;  // from here on every camera has its frames
    bool dropped = false;
    std::vector<int64_t> rates;
    const Camera* ref = nullptr;  // the last one, of those on the pulses if there are any
    for(const auto& [id, cam] : cameras) {
        if(cam.firstNs == 0) continue;
        minPeriodNs = std::min(minPeriodNs, cam.periodNs);
        earliestNs = std::min(earliestNs, cam.firstNs);
        lastNs = std::max(lastNs, cam.firstNs);
        steadyNs = std::max({steadyNs, cam.firstNs + std::max(cam.periodNs * 3 / 2, STREAM_GAP_NS), cam.droppedNs + cam.periodNs / 2 + 1});
        dropped = dropped || cam.droppedNs != 0;
        rates.push_back(std::llround(1e12 / static_cast<double>(cam.periodNs)));
        if(ref == nullptr || std::make_pair(cam.fsync, cam.firstNs) > std::make_pair(ref->fsync, ref->firstNs)) ref = &cam;
    }
    if(pulseWaiters.empty() && !dropped && lastNs - earliestNs < minPeriodNs / 4) return {lastNs, steadyNs};
    if(!ref->fsync && plannedNs != 0) {  // cameras with different frame rates have frames at the same time once per period of the common rate
        const int64_t ownNs = plannedNs + gridBoundaryAtOrAfter(std::max<int64_t>(steadyNs - plannedNs, 0), commonGridMilliFps(rates));
        return {ownNs, ownNs};
    }
    for(const auto& cam : pulseWaiters) steadyNs = std::max(steadyNs, hooks.nowNs() + PULSE_WAITER_LEAD_NS + streamOnBeforeNs(cam.gridMilliFps));
    const int64_t ownNs = ref->firstNs + (steadyNs - ref->firstNs + ref->periodNs - 1) / ref->periodNs * ref->periodNs;
    for(const auto& cam : pulseWaiters) cam.start(ownNs);
    pulseWaiters.clear();
    return {ownNs, ownNs};
}

int64_t FrameStart::holdNs() const {  // until then no camera drops a frame that waits
    int64_t minNs = std::numeric_limits<int64_t>::max();
    for(const auto& [id, cam] : cameras) {
        if(cam.firstNs == 0) continue;
        size_t used = 1;
        for(const auto& [output, frames] : cam.waiting) used = std::max(used, frames.size());
        minNs = std::min(minNs, hooks.nowNs() + static_cast<int64_t>(cam.maxWaiting - std::min(used, cam.maxWaiting)) * cam.periodNs);
    }
    return minNs;
}

void FrameStart::decide(int64_t endNs, size_t registeredCameras) {
    if(ownStartNs == 0) {
        const size_t expected = std::max(registeredCameras, cameras.size());
        const size_t streaming = std::count_if(cameras.begin(), cameras.end(), [](const auto& c) { return c.second.firstNs != 0; });
        if(streaming + pulseWaiters.size() < expected) {
            if(endNs - firstNs <= STREAM_WAIT_NS) return;
            hooks.warn("Camera start: only " + std::to_string(streaming) + " of " + std::to_string(expected) + " cameras stream, beginning without the others");
        }
        const auto own = ownStart();
        ownStartNs = own.startNs;
        reportedNs = endNs;
        if(syncGeneration == 0) {
            startNs = ownStartNs;
        } else if(!hooks.report(syncGeneration, ownStartNs, own.steadyNs, holdNs())) {
            hooks.warn("Synchronized start: no connection to the host, the frames here count on their own");
            startNs = ownStartNs;
        }
    } else if(endNs - reportedNs > HOST_WAIT_NS) {
        hooks.warn("Synchronized start: no common start of the frames from the host, the frames here count on their own");
        startNs = ownStartNs;
    }
}

uint32_t FrameStart::countSkipped(Camera& cam, const Frame& frame) {
    if(frame.endNs > 0 && (!cam.newest.has_value() || (frame.number > cam.newest->first && frame.endNs > cam.newest->second))) {
        if(cam.newest.has_value()) {  // more periods than numbers passed. Fewer is normal: some sensors run faster than requested
            const int64_t periods = std::llround(static_cast<double>(frame.endNs - cam.newest->second) / static_cast<double>(cam.periodNs));
            const int64_t missing = periods - static_cast<int64_t>(frame.number - cam.newest->first);
            if(missing > 0) cam.skipped[frame.number] = static_cast<uint32_t>(missing) + (cam.skipped.empty() ? 0 : cam.skipped.rbegin()->second);
            if(cam.skipped.size() > MAX_SKIPS) cam.skipped.erase(cam.skipped.begin());
        }
        cam.newest = {frame.number, frame.endNs};
    }
    const auto next = cam.skipped.upper_bound(frame.number);
    return next == cam.skipped.begin() ? 0 : std::prev(next)->second;
}

void FrameStart::push(const Frame& frame, size_t registeredCameras, Send send) {
    std::vector<std::pair<uint32_t, Send>> ready;
    {
        std::lock_guard<std::mutex> lock(mtx);
        auto& cam = cameras.at(frame.cameraId);
        cam.maxWaiting = std::max(frame.poolFrames, CAMERA_BUFFERS) - CAMERA_BUFFERS;
        if(cam.firstNs == 0) cam.firstNs = frame.endNs;
        if(firstNs == 0) firstNs = frame.endNs;
        if(startNs == 0) decide(frame.endNs, registeredCameras);
        auto& waiting = cam.waiting[frame.output];
        waiting.push_back({frame.number + countSkipped(cam, frame), frame.endNs, std::move(send)});
        if(startNs == 0) {
            if(waiting.size() > cam.maxWaiting) {
                cam.droppedNs = std::max(cam.droppedNs, waiting.front().endNs);
                waiting.pop_front();
            }
            return;
        }
        for(; !waiting.empty() && ready.size() < MAX_SENT_FRAMES; waiting.pop_front()) {
            auto& next = waiting.front();
            if(!cam.base.has_value()) {
                const int64_t sinceStartNs = next.endNs - startNs;
                if(sinceStartNs < -cam.periodNs / 2) continue;
                cam.base = next.number - std::llround(static_cast<double>(sinceStartNs) / static_cast<double>(cam.periodNs));  // by time: frames can be lost
            }
            if(next.number >= *cam.base) ready.emplace_back(static_cast<uint32_t>(next.number - *cam.base), std::move(next.send));
        }
    }
    for(auto& [number, sendFrame] : ready) sendFrame(number);
}

FrameStart::CountFrom FrameStart::countFrom(uint32_t generation, int64_t firstFrameNs) {
    std::lock_guard<std::mutex> lock(mtx);
    if(generation != syncGeneration || startNs != 0) return CountFrom::STALE;
    startNs = firstFrameNs;
    const bool late = std::any_of(cameras.begin(), cameras.end(), [&](const auto& c) { return c.second.droppedNs >= startNs - c.second.periodNs / 2; });
    return late ? CountFrom::LATE : CountFrom::OK;
}

}  // namespace gate
}  // namespace dai
