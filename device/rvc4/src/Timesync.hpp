#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <thread>
#include <string>
#include <functional>
#include <atomic>
#include <condition_variable>
#include <mutex>

class Timesync {
    static const bool PRINT_DEBUG;
    static std::atomic<int> instanceCounter;

    std::string streamName;
    std::function<void(const struct timespec&)> callback = nullptr;
    std::thread thread;
    std::atomic<bool> threadRunning{true};
    mutable std::mutex synchronizedOffsetMutex;
    struct timespec synchronizedOffset;
    int instanceNum;

    std::mutex syncMtx;
    std::condition_variable syncCv;
    std::atomic<bool> firstSyncComplete{false};

    std::atomic<std::chrono::milliseconds> syncPeriod;
    std::atomic<int> syncNumSamples;
    std::atomic<bool> syncRandom;

    void updateSyncOffset(struct timespec);
    void updateSyncOffsetNanos(uint64_t offsetNanos);

    std::atomic<uint64_t> udpToken{0};
    bool runUdp(bool retry);
    std::atomic<uint64_t> usbToken{0};
    bool runUsb();

    double time_offset;  // Ported from MAVLINK
    double time_skew;

    uint32_t sequence;
    double filter_alpha;
    double filter_beta;

    float filter_alpha_initial;
    float filter_beta_initial;
    float filter_alpha_final;
    float filter_beta_final;
    int convergence_window;

    int max_rtt_sample;
    int max_deviation_sample;
    int max_cons_high_rtt;
    int max_cons_high_deviation;
    int high_rtt_count;
    int high_deviation_count;

    void add_timesync_observation(int64_t offset_ns, uint64_t local_time_ns, uint64_t remote_time_ns);
    void add_sample(int64_t offset_ns);
    void reset_filter();
    inline bool sync_converged();
    uint64_t get_monotonic_now(void);

public:
    enum Implementation {
        DEFAULT = 0,
        MAVLINK = 1,
        MEDIAN = 2
    };
private:
    Implementation impl;
public:

    Timesync(std::string name);
    Timesync(std::string name, Implementation);
    ~Timesync(){ threadRunning = false; if(thread.joinable()) thread.join(); }
    void startSyncWait(std::chrono::milliseconds period, int numSamples, bool random = true);
    void startSync(std::chrono::milliseconds period, int numSamples, bool random = true);
    void setSyncCallback(std::function<void(const struct timespec&)> cb);
    struct timespec getSyncOffset() const;
    struct timespec getSyncTime() const;

    void setUdpToken(uint64_t token);
    static constexpr int TIMESYNC_UDP_PORT = 11493;
    bool setUsbToken(uint64_t token);

    static struct timespec getDefaultSynchronizedOffset();
    static struct timespec getDefaultSynchronizedTimestamp();
    static bool qtimerToHost(int64_t qtimerNs, int64_t& hostNs);

    using RpcPayload = std::array<uint8_t, 32>;
    static constexpr uint16_t RPC_UNKNOWN_METHOD = 0xffff;
    static void addRpcHandler(std::function<uint16_t(uint16_t method, const RpcPayload& in, RpcPayload& out)> handler);
    static bool callHost(uint16_t method, const RpcPayload& payload);

};

namespace sync_start {
enum Method : uint16_t { ARM = 1, READY = 2, START_AT = 3, COUNTING = 4, COUNT_FROM = 5 };
enum Status : uint16_t { OK = 0, LATE = 1, STALE = 2, OLD_OS = 3 };
#pragma pack(push, 1)
struct Arm {  // host -> device before its pipeline starts: hold the cameras, the pipeline runs this many here
    uint32_t generation;
    uint16_t cameras;
};
struct Ready {  // device -> host: all cameras configured, stream-on held
    uint32_t generation;
    uint16_t cameras;
    int64_t gridMilliFps;    // rate (mHz) whose frame grid boundaries all the cameras here share (gcd of their rates)
    int64_t ptpMinusHostNs;  // TIME_PTP cameras here: PTP time - host time, for a start on the PTP grid; 0 = none
    int64_t leadNs;          // the cameras here need the start time this long before it
};
struct StartAt {  // host -> device: stream on at this host steady-clock time; a LATE reply carries int64_t lateNs
    uint32_t generation;
    int64_t startHostNs;
};
struct Counting {  // device -> host: all cameras here have a frame at this time
    uint32_t generation;
    int64_t fromHostNs;
    int64_t steadyHostNs;  // and from this one on all their frames: the second one of a stream can be missing
    int64_t holdHostNs;    // it holds these frames until then
};
struct CountFrom {  // host -> device: the frames at this host steady-clock time get number 0; LATE: some of them are dropped already
    uint32_t generation;
    int64_t fromHostNs;
};
#pragma pack(pop)
}  // namespace sync_start
