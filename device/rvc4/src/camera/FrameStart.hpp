#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace dai {
namespace gate {

int64_t frameGridMilliFps(float fps);  // rate in mHz of the frame grid of a camera
int64_t gridBoundaryAtOrAfter(int64_t timeNs, int64_t milliFps);
int64_t gridBoundaryNearest(int64_t timeNs, int64_t milliFps);
int64_t commonGridMilliFps(const std::vector<int64_t>& rates);  // rate whose boundaries all share, the fastest one if they share none within a second
int64_t streamOnBeforeNs(int64_t milliFps);                     // up to two discarded frames and the exposure pass between stream-on and first frame

class FrameStart {  // the frames of all cameras of this board, or of all devices, count from 0 at the same moment. Times: QTimer
   public:
    static constexpr int64_t STREAM_WAIT_NS = 2000000000;  // for a camera that sends no frames
    static constexpr int64_t HOST_WAIT_NS = 5000000000;    // for the start of all devices, from the report of the own one

    struct Hooks {
        std::function<int64_t()> nowNs;
        std::function<bool(uint32_t generation, int64_t startNs, int64_t steadyNs, int64_t holdNs)> report;  // to the host that decides; false: not possible
        std::function<void(const std::string&)> warn;
    };
    struct PulseWaiter {  // cannot run on the frame sync pulses (another rate), streams on when their times are known
        int64_t gridMilliFps;
        std::function<void(int64_t firstFrameNs)> start;
    };
    struct Frame {
        int cameraId;
        std::string output;
        uint32_t number;    // of its request: a picture without a free buffer has none
        int64_t endNs;      // end of its exposure: that is what the frame sync aligns. 0 = not known
        size_t poolFrames;  // of its output
    };
    using Send = std::function<void(uint32_t number)>;
    enum class CountFrom { OK, LATE, STALE };

    explicit FrameStart(Hooks hooks);

    void addCamera(int cameraId, int64_t periodNs, bool fsync);
    void plan(int64_t firstFrameNs, uint32_t syncGeneration);  // 0 = this board alone, else the host decides about the start
    void waitForPulses(std::vector<PulseWaiter> cameras);
    void startWithoutPulses();                                           // no camera on the pulses sends frames
    void push(const Frame& frame, size_t registeredCameras, Send send);  // sends it with its number, now or with a later frame of its output
    CountFrom countFrom(uint32_t generation, int64_t firstFrameNs);

   private:
    struct Waiting {
        uint32_t number;
        int64_t endNs;
        Send send;
    };
    struct Camera {
        int64_t periodNs = 0;
        bool fsync = false;
        int64_t firstNs = 0;                                 // its first frame, 0 = not yet
        int64_t droppedNs = 0;                               // the last frame that was dropped, 0 = none
        size_t maxWaiting = 0;                               // frames per output
        std::optional<int64_t> base;                         // the frame that has number 0
        std::optional<std::pair<uint32_t, int64_t>> newest;  // number and endNs of its newest frame
        std::map<uint32_t, uint32_t> skipped;                // pictures without a request before the frame with this number, from it on
        std::map<std::string, std::deque<Waiting>> waiting;
    };

    static uint32_t countSkipped(Camera& cam, const Frame& frame);
    void decide(int64_t endNs, size_t registeredCameras);
    struct OwnStart {
        int64_t startNs;
        int64_t steadyNs;  // from here on no frame is missing, the one after startNs can be
    };
    OwnStart ownStart();
    int64_t holdNs() const;

    const Hooks hooks;
    std::mutex mtx;
    std::map<int, Camera> cameras;
    std::vector<PulseWaiter> pulseWaiters;
    int64_t firstNs = 0;    // of the first camera that streams
    int64_t plannedNs = 0;  // start time of the cameras, 0 = none
    int64_t startNs = 0;    // 0 = not known yet
    uint32_t syncGeneration = 0;
    int64_t ownStartNs = 0;  // reported to the host, 0 = not yet
    int64_t reportedNs = 0;
};

}  // namespace gate
}  // namespace dai
