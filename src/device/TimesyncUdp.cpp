#include "device/TimesyncUdp.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <numeric>
#include <optional>

#include "utility/Environment.hpp"
#include "utility/Logging.hpp"

#if defined(__linux__) || defined(__APPLE__)
    #include <arpa/inet.h>
    #include <netdb.h>
    #include <netinet/in.h>
    #include <poll.h>
    #include <sys/socket.h>
    #include <unistd.h>

    #include <cerrno>
    #include <ctime>
    #ifdef __linux__
        #include <linux/errqueue.h>
        #include <linux/net_tstamp.h>
        #include <sched.h>
    #else
        #include <pthread.h>
        #include <sys/event.h>
        #include <sys/qos.h>
    #endif
    #define DAI_TIMESYNC_UDP 1
#elif defined(_WIN32)
    #include <winsock2.h>
    #include <ws2tcpip.h>

    #include <cerrno>
    #define DAI_TIMESYNC_UDP 1
#endif
#if defined(DAI_TIMESYNC_UDP) && defined(DEPTHAI_ENABLE_LIBUSB)
    #include <libusb-1.0/libusb.h>

    #include "XLink/XLink.h"
#endif

namespace dai {

#ifdef DAI_TIMESYNC_UDP
namespace {

constexpr uint32_t UDP_MAGIC = 0x55535444;  // "DTSU"
constexpr uint16_t UDP_VERSION = 3;
enum UdpMsgType : uint16_t { UDP_HELLO = 1, UDP_REQ = 2, UDP_RESP = 3, UDP_FUP = 4, UDP_RPC_CALL = 5, UDP_RPC_REPLY = 6 };
constexpr uint32_t UDP_FLAG_KERNEL_STAMPS = 1;  // FUP: t2/t3 are kernel stamps (else application stamps)
constexpr uint32_t UDP_FLAG_INVALID = 2;        // FUP: this exchange could not be stamped
    #pragma pack(push, 1)
struct UdpMsg {
    uint32_t magic;
    uint16_t version;
    uint16_t type;
    uint64_t token;
    uint64_t seq;
    int64_t t2;  // RESP
    int64_t t3;  // FUP
    uint32_t flags;
    uint32_t reserved;
    int64_t reserved2;
};
struct UdpRpc {
    uint32_t magic;
    uint16_t version;
    uint16_t type;  // UDP_RPC_CALL or UDP_RPC_REPLY
    uint64_t token;
    uint32_t callId;
    uint16_t method;
    uint16_t status;  // reply
    uint8_t payload[32];
};
    #pragma pack(pop)
static_assert(sizeof(UdpMsg) == 56, "wire format");
static_assert(sizeof(UdpRpc) == sizeof(UdpMsg), "one packet size on the socket");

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
    int64_t gridMilliFps;    // rate (mHz) whose frame grid boundaries all the device's cameras share (gcd of their rates)
    int64_t ptpMinusHostNs;  // TIME_PTP cameras on the device: PTP time - host time, for a start on the PTP grid; 0 = none
    int64_t leadNs;          // the device's cameras need the start time this long before it
};
struct StartAt {  // host -> device: stream on at this host steady-clock time; a LATE reply carries int64_t lateNs
    uint32_t generation;
    int64_t startHostNs;
};
struct Counting {  // device -> host: all the device's cameras have a frame at this time
    uint32_t generation;
    int64_t fromHostNs;
    int64_t steadyHostNs;  // and from this one on all their frames: the second one of a stream can be missing
    int64_t holdHostNs;    // the device holds these frames until then
};
struct CountFrom {  // host -> device: the frames at this host steady-clock time get number 0; LATE: some of them are dropped already
    uint32_t generation;
    int64_t fromHostNs;
};
    #pragma pack(pop)
}  // namespace sync_start

constexpr int64_t NS_PER_MILLIHZ_PERIOD = 1000000000000;  // period in ns = this / rate in mHz

int64_t gridBoundaryAtOrAfter(int64_t timeNs, int64_t milliFps) {
    const int64_t slot =
        timeNs / NS_PER_MILLIHZ_PERIOD * milliFps + (timeNs % NS_PER_MILLIHZ_PERIOD * milliFps + NS_PER_MILLIHZ_PERIOD - 1) / NS_PER_MILLIHZ_PERIOD;
    return slot / milliFps * NS_PER_MILLIHZ_PERIOD + (slot % milliFps * NS_PER_MILLIHZ_PERIOD + milliFps / 2) / milliFps;
}

namespace dai_ptp {
enum Method : uint16_t { QUERY = 16, START = 17 };
enum Status : uint16_t { OK = 0, OS_PTP = 1, OLD_OS = 2 };
enum Os : uint8_t { OS_OFF = 0, OS_FRAMES = 1, OS_NO_FRAMES = 2 };  // /etc/luxonis-ptp.conf: no PTP, PTP for frames, PTP only
enum Role : uint8_t { NONE = 0, MASTER = 1, SLAVE = 2 };
enum State : uint8_t { STOPPED = 0, STARTING = 1, LOCKED = 2, FAILED = 3 };  // LOCKED: serving / slave within 1 us
    #pragma pack(push, 1)
struct Info {  // QUERY reply
    uint8_t os;
    uint8_t role;
    uint8_t state;
    uint8_t domain;
    uint8_t mac[6];        // the device's eth0
    uint8_t masterMac[6];  // a slave's master
    int64_t offsetNs;      // a slave's last |offset| (or max of the last summary), -1 = none yet
};
struct Start {  // START call: run in this role (ptp4l restarts if role, domain or master differ, or it stopped)
    uint8_t role;
    uint8_t domain;
    uint8_t masterMac[6];
};
    #pragma pack(pop)
}  // namespace dai_ptp

constexpr auto RPC_RESEND_FIRST = std::chrono::milliseconds(2);  // then doubling, up to RPC_RESEND_MAX
constexpr auto RPC_RESEND_MAX = std::chrono::milliseconds(50);
constexpr auto SYNC_ARM_DEADLINE = std::chrono::seconds(8);         // on a slow network: a device that is not armed starts on its own
constexpr auto SYNC_ARM_SILENT_DEADLINE = std::chrono::seconds(1);  // UDP never worked, a firewall can block it
constexpr auto SYNC_READY_TIMEOUT = std::chrono::seconds(10);
constexpr auto SYNC_START_MARGIN = std::chrono::milliseconds(50);   // READY of the last device -> START_AT at every device
constexpr auto SYNC_DEFAULT_LEAD = std::chrono::milliseconds(100);  // of a device that reports none
constexpr auto SYNC_START_DEADLINE = std::chrono::milliseconds(100);
constexpr auto SYNC_FRAMES_TIMEOUT = std::chrono::seconds(10);     // start -> first device with frames of all its cameras
constexpr auto SYNC_COUNTING_TIMEOUT = std::chrono::seconds(4);    // first -> last one
constexpr auto SYNC_COUNT_MARGIN = std::chrono::milliseconds(10);  // COUNT_FROM has to be at a device before it drops the frames it holds...
constexpr auto SYNC_COUNT_DELAY = std::chrono::milliseconds(150);  // ...else the counting begins this much later
constexpr auto SYNC_SAME_START = std::chrono::milliseconds(1);     // the devices' times of one frame differ by the errors of their clocks
constexpr auto PTP_CALL_DEADLINE = std::chrono::milliseconds(300);
constexpr uint8_t PTP_DOMAIN = 74;                           // depthai's own PTP; the OS's PTP and most other masters use the default 0
constexpr auto PTP_LOCK_TIMEOUT = std::chrono::seconds(10);  // READY -> start at most
constexpr auto PTP_LOCK_POLL = std::chrono::milliseconds(50);
constexpr auto PTP_REACH_TIMEOUT = std::chrono::seconds(3);  // START -> first offset of every slave

std::mutex registryMtx;
std::map<const void*, TimesyncUdpResponder*> responders;
std::map<const void*, std::shared_ptr<SyncStartGroup>> groups;
std::atomic<uint32_t> lastGeneration{0};

template <typename F>
bool withResponder(const void* device, F&& fn) {
    std::lock_guard<std::mutex> lock(registryMtx);
    auto it = responders.find(device);
    if(it == responders.end()) return false;
    fn(*it->second);
    return true;
}

std::vector<std::optional<std::pair<uint16_t, TimesyncUdpResponder::RpcPayload>>> callAll(const std::vector<const void*>& devices,
                                                                                          uint16_t method,
                                                                                          const std::vector<TimesyncUdpResponder::RpcPayload>& payloads,
                                                                                          std::chrono::milliseconds deadline) {
    std::vector<std::optional<std::pair<uint16_t, TimesyncUdpResponder::RpcPayload>>> replies(devices.size());
    std::mutex mtx;
    std::condition_variable cv;
    size_t pending = 0;
    for(size_t i = 0; i < devices.size(); i++) {
        {
            std::lock_guard<std::mutex> lock(mtx);
            ++pending;
        }
        const bool sent = withResponder(devices[i], [&, i](TimesyncUdpResponder& responder) {
            responder.call(method, payloads[i], deadline, [&, i](bool replied, uint16_t status, const TimesyncUdpResponder::RpcPayload& reply) {
                std::lock_guard<std::mutex> lock(mtx);
                if(replied) replies[i] = std::make_pair(status, reply);
                --pending;
                cv.notify_all();
            });
        });
        if(!sent) {
            std::lock_guard<std::mutex> lock(mtx);
            --pending;
        }
    }
    std::unique_lock<std::mutex> lock(mtx);
    cv.wait(lock, [&] { return pending == 0; });
    return replies;
}

std::string macString(const uint8_t* mac) {
    char s[18];
    snprintf(s, sizeof(s), "%02x:%02x:%02x:%02x:%02x:%02x", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    return s;
}

std::vector<const void*> waitPtp(const std::vector<const void*>& slaves,
                                 std::chrono::nanoseconds timeout,
                                 const std::function<bool(const dai_ptp::Info&)>& done,
                                 const std::function<bool()>& stop) {  // returns the slaves that are not done in time
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    std::vector<const void*> waiting = slaves;
    while(!waiting.empty()) {
        const auto replies = callAll(waiting, dai_ptp::QUERY, std::vector<TimesyncUdpResponder::RpcPayload>(waiting.size()), PTP_CALL_DEADLINE);
        std::vector<const void*> still;
        for(size_t i = 0; i < waiting.size(); i++) {
            dai_ptp::Info info{};
            if(replies[i] && replies[i]->first == dai_ptp::OK) memcpy(&info, replies[i]->second.data(), sizeof(info));
            if(info.state == dai_ptp::FAILED) {
                logger::warn("PTP frame sync: the slave {} stopped", macString(info.mac));
                return waiting;
            }
            if(!done(info)) still.push_back(waiting[i]);
        }
        waiting.swap(still);
        if(waiting.empty() || stop() || std::chrono::steady_clock::now() + PTP_LOCK_POLL > deadline) break;
        std::this_thread::sleep_for(PTP_LOCK_POLL);
    }
    return waiting;
}

constexpr auto HELLO_FAST = std::chrono::milliseconds(2);  // until the first REQ, for the first few seconds: the firmware
constexpr auto HELLO_FAST_FOR = std::chrono::seconds(3);
constexpr auto HELLO_SLOW = std::chrono::milliseconds(500);     // no REQ yet: the firmware may still pick the UDP path up
constexpr auto USB_HELLO_FAST = std::chrono::milliseconds(20);  // USB: the firmware's read is waiting before the first one
constexpr unsigned int USB_WRITE_TIMEOUT_MS = 100;              // the device always reads; past this a packet is lost

int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

constexpr auto UDP_NO_SOCKET = static_cast<TimesyncUdpResponder::Socket>(-1);  // -1, INVALID_SOCKET on Windows

constexpr auto SPIN_LEAD = std::chrono::microseconds(1500);  // the responder busy-polls its socket from this long before the expected REQ
constexpr auto SPIN_LATE = std::chrono::microseconds(2500);  // until the REQ comes, at most until this long after the expected time
constexpr double SPIN_MARGIN_MIN_US = 300;                   // and starts earlier by this plus how late its timed waits end
constexpr double SPIN_MARGIN_MAX_US = 20000;

class SpinWindow {  // keeps the CPU awake around each REQ: no deep idle state between the packet and its timestamp
   public:
    using Clock = std::chrono::steady_clock;

    explicit SpinWindow(TimesyncUdpResponder::Socket socketFd)
        : sock(socketFd), mode(utility::getEnvAs<int>("DEPTHAI_TIMESYNC_SPIN", 2)) {  // 0 = off, 1 = spin, 2 = spin on the CPU that receives the REQs
    #ifdef __APPLE__
        if(mode > 0) pthread_set_qos_class_self_np(QOS_CLASS_USER_INTERACTIVE, 0);  // the class whose timers macOS coalesces least
    #endif
    }
    ~SpinWindow() {
    #ifdef __APPLE__
        if(kq >= 0) close(kq);
    #elif defined(_WIN32)
        if(readable != WSA_INVALID_EVENT) {
            WSAEventSelect(sock, nullptr, 0);
            WSACloseEvent(readable);
        }
        if(timer != nullptr) CloseHandle(timer);
    #endif
    }
    SpinWindow(const SpinWindow&) = delete;
    SpinWindow& operator=(const SpinWindow&) = delete;
    SpinWindow(SpinWindow&&) = delete;
    SpinWindow& operator=(SpinWindow&&) = delete;

    bool before(Clock::time_point now, int& timeoutMs) {  // true = spin now; else the wait may end early, when the window opens
        wakeAt = {};
        if(mode <= 0 || expected == Clock::time_point{}) return false;
        const double marginUs = std::clamp(lateUs + SPIN_MARGIN_MIN_US, SPIN_MARGIN_MIN_US, SPIN_MARGIN_MAX_US);
        const auto open = expected - SPIN_LEAD - std::chrono::microseconds(static_cast<int64_t>(marginUs));
        closeAt = expected + SPIN_LATE;
        if(now >= closeAt) return false;
        if(now + std::chrono::milliseconds(1) > open) return true;
        const int ms = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(open - now).count());
        if(ms < timeoutMs) {
            timeoutMs = ms;
            wakeAt = open;
        }
        return false;
    }

    template <class Poll>
    int wait(Poll pollFn, bool spinNow, int timeoutMs) {
        if(spinNow) {
            int r = 0;
            while((r = pollFn(0)) == 0 && Clock::now() < closeAt) {
            }
            return r;
        }
        if(wakeAt == Clock::time_point{}) return pollFn(timeoutMs);
        int r = preciseWait(timeoutMs);
        if(r == NO_PRECISE_WAIT) r = pollFn(timeoutMs);
        if(r >= 0) lateUs = std::max(std::chrono::duration<double, std::micro>(Clock::now() - wakeAt).count(), lateUs * 0.98);
        return r;
    }

    void request(Clock::time_point at) {
        if(mode <= 0) return;
        const auto interval = at - lastReq;
        if(lastReq != Clock::time_point{} && interval > Clock::duration::zero() && interval < std::chrono::seconds(1)) {
            if(period == Clock::duration::zero() || interval > period * 13 / 10 || interval < period * 7 / 10) {
                period = interval;  // the firmware's fast start, or a lost REQ: start over
            } else {
                period += (interval - period) / 10;
            }
        }
        lastReq = at;
        if(period != Clock::duration::zero()) expected = at + period;
        if(mode >= 2) pin();
    }

   private:
    static constexpr int NO_PRECISE_WAIT = -2;

    #ifdef __APPLE__
    int preciseWait(int) {  // a poll() timeout ends up to 2 ms late (timer coalescing), a NOTE_CRITICAL kqueue timer on time
        if(kq < 0) {
            if(noPreciseWait) return NO_PRECISE_WAIT;
            kq = kqueue();
            struct kevent readEvent;
            EV_SET(&readEvent, sock, EVFILT_READ, EV_ADD, 0, 0, nullptr);
            if(kq < 0 || kevent(kq, &readEvent, 1, nullptr, 0, nullptr) < 0) {
                if(kq >= 0) close(kq);
                kq = -1;
                noPreciseWait = true;
                return NO_PRECISE_WAIT;
            }
        }
        const int64_t us = std::max<int64_t>(1, std::chrono::duration_cast<std::chrono::microseconds>(wakeAt - Clock::now()).count());
        struct kevent timerEvent;
        EV_SET(&timerEvent, 1, EVFILT_TIMER, EV_ADD | EV_ONESHOT, NOTE_USECONDS | NOTE_CRITICAL, us, nullptr);
        struct kevent fired[2];
        const int n = kevent(kq, &timerEvent, 1, fired, 2, nullptr);
        bool isReadable = false, timedOut = false;
        for(int i = 0; i < n; ++i) {
            isReadable = isReadable || fired[i].filter == EVFILT_READ;
            timedOut = timedOut || fired[i].filter == EVFILT_TIMER;
        }
        if(!timedOut) {
            EV_SET(&timerEvent, 1, EVFILT_TIMER, EV_DELETE, 0, 0, nullptr);
            kevent(kq, &timerEvent, 1, nullptr, 0, nullptr);
        }
        return n < 0 ? -1 : (isReadable ? 1 : 0);
    }
    #elif defined(_WIN32)
    int preciseWait(int timeoutMs) {  // a WSAPoll timeout ends up to a timer tick (15.6 ms) late, a high resolution timer within about 1 ms
        if(timer == nullptr) {
            if(noPreciseWait) return NO_PRECISE_WAIT;
            timer = CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
            readable = WSACreateEvent();
            if(timer == nullptr || readable == WSA_INVALID_EVENT || WSAEventSelect(sock, readable, FD_READ) != 0) {
                if(readable != WSA_INVALID_EVENT) WSACloseEvent(readable);
                if(timer != nullptr) CloseHandle(timer);
                readable = WSA_INVALID_EVENT;
                timer = nullptr;
                noPreciseWait = true;
                return NO_PRECISE_WAIT;
            }
        }
        WSAResetEvent(readable);
        WSAPOLLFD p = {sock, POLLIN, 0};
        if(WSAPoll(&p, 1, 0) > 0) return 1;
        LARGE_INTEGER due;
        due.QuadPart = -std::max<int64_t>(1, std::chrono::duration_cast<std::chrono::nanoseconds>(wakeAt - Clock::now()).count() / 100);
        if(!SetWaitableTimer(timer, &due, 0, nullptr, nullptr, FALSE)) return NO_PRECISE_WAIT;
        const HANDLE handles[] = {readable, timer};
        const DWORD w = WaitForMultipleObjects(2, handles, FALSE, static_cast<DWORD>(timeoutMs) + 20);
        if(w != WAIT_OBJECT_0 + 1) CancelWaitableTimer(timer);
        return w == WAIT_OBJECT_0 ? 1 : (w == WAIT_FAILED ? -1 : 0);
    }
    #else
    static int preciseWait(int) {  // a poll() timeout ends within the timer slack (50 us)
        return NO_PRECISE_WAIT;
    }
    #endif

    int incomingCpu() const {  // the CPU that receives the REQs and takes their kernel timestamp, -1 = unknown (macOS)
    #ifdef __linux__
        int cpu = -1;
        socklen_t len = sizeof(cpu);
        return getsockopt(sock, SOL_SOCKET, SO_INCOMING_CPU, &cpu, &len) == 0 ? cpu : -1;
    #elif defined(_WIN32)
        SOCKET_PROCESSOR_AFFINITY rss{};
        DWORD bytes = 0;
        if(WSAIoctl(sock, SIO_QUERY_RSS_PROCESSOR_INFO, nullptr, 0, &rss, sizeof(rss), &bytes, nullptr, nullptr) != 0) return -1;
        return rss.Processor.Group * 64 + rss.Processor.Number;
    #else
        return -1;
    #endif
    }

    static bool runOn(int cpu) {
    #ifdef __linux__
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(cpu, &set);
        return sched_setaffinity(0, sizeof(set), &set) == 0;
    #elif defined(_WIN32)
        GROUP_AFFINITY affinity{};
        affinity.Group = static_cast<WORD>(cpu / 64);
        affinity.Mask = static_cast<KAFFINITY>(1) << (cpu % 64);
        return SetThreadGroupAffinity(GetCurrentThread(), &affinity, nullptr) != 0;
    #else
        (void)cpu;
        return false;
    #endif
    }

    void pin() {
        const int cpu = incomingCpu();
        if(cpu < 0 || cpu == pinnedCpu || !runOn(cpu)) return;
        pinnedCpu = cpu;
        logger::debug("UDP timesync: the responder runs on CPU {}, which receives the device's requests", cpu);
    }

    TimesyncUdpResponder::Socket sock;
    int mode;
    Clock::time_point lastReq, expected, closeAt, wakeAt;
    Clock::duration period = Clock::duration::zero();
    double lateUs = 0;
    int pinnedCpu = -1;
    #ifdef __APPLE__
    int kq = -1;
    bool noPreciseWait = false;
    #elif defined(_WIN32)
    HANDLE timer = nullptr;
    WSAEVENT readable = WSA_INVALID_EVENT;
    bool noPreciseWait = false;
    #endif
};

    #ifdef _WIN32
bool winsockReady() {  // once per process, never cleaned up
    static const bool ready = [] {
        WSADATA data;
        return WSAStartup(MAKEWORD(2, 2), &data) == 0;
    }();
    return ready;
}
    #endif

void closeSocket(TimesyncUdpResponder::Socket fd) {
    #ifdef _WIN32
    closesocket(fd);
    #else
    close(fd);
    #endif
}

bool sendDatagram(TimesyncUdpResponder::Socket fd, const void* data, size_t size) {
    #ifdef _WIN32
    return send(fd, static_cast<const char*>(data), static_cast<int>(size), 0) == static_cast<int>(size);
    #else
    return send(fd, data, size, 0) == static_cast<ssize_t>(size);
    #endif
}

    #ifdef __linux__
int64_t clockNs(clockid_t id) {
    struct timespec ts;
    clock_gettime(id, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

int64_t realtimeMinusSteady() {
    int64_t best = INT64_MAX, off = 0;
    for(int i = 0; i < 3; i++) {
        const int64_t m0 = steadyNs();
        const int64_t r = clockNs(CLOCK_REALTIME);
        const int64_t m1 = steadyNs();
        if(m1 - m0 < best) {
            best = m1 - m0;
            off = r - (m0 + (m1 - m0) / 2);
        }
    }
    return off;
}

int64_t cmsgStamp(struct msghdr* mh) {
    for(struct cmsghdr* c = CMSG_FIRSTHDR(mh); c; c = CMSG_NXTHDR(mh, c)) {
        if(c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPING) {
            struct scm_timestamping st;
            memcpy(&st, CMSG_DATA(c), sizeof(st));
            return static_cast<int64_t>(st.ts[0].tv_sec) * 1000000000LL + st.ts[0].tv_nsec;
        }
    }
    return 0;
}

int64_t txStamp(int fd, uint32_t minKey, int timeoutMs, uint32_t& key) {
    const int64_t deadline = steadyNs() + timeoutMs * 1000000LL;
    for(;;) {
        char ctrl[512], data[64];
        struct iovec iov = {data, sizeof(data)};
        struct msghdr mh = {};
        mh.msg_iov = &iov;
        mh.msg_iovlen = 1;
        mh.msg_control = ctrl;
        mh.msg_controllen = sizeof(ctrl);
        if(recvmsg(fd, &mh, MSG_ERRQUEUE | MSG_DONTWAIT) >= 0) {
            int64_t t = 0;
            bool haveKey = false;
            uint32_t k = 0;
            for(struct cmsghdr* c = CMSG_FIRSTHDR(&mh); c; c = CMSG_NXTHDR(&mh, c)) {
                if(c->cmsg_level == SOL_SOCKET && c->cmsg_type == SCM_TIMESTAMPING) {
                    struct scm_timestamping st;
                    memcpy(&st, CMSG_DATA(c), sizeof(st));
                    t = static_cast<int64_t>(st.ts[0].tv_sec) * 1000000000LL + st.ts[0].tv_nsec;
                }
                if(c->cmsg_level == SOL_IP && c->cmsg_type == IP_RECVERR) {
                    struct sock_extended_err e;
                    memcpy(&e, CMSG_DATA(c), sizeof(e));
                    if(e.ee_origin == SO_EE_ORIGIN_TIMESTAMPING) {
                        k = e.ee_data;
                        haveKey = true;
                    }
                }
            }
            if(t && haveKey && static_cast<int32_t>(k - minKey) >= 0) {
                key = k;
                return t;
            }
            continue;
        }
        const int64_t left = (deadline - steadyNs()) / 1000000LL;
        if(left <= 0) return 0;
        struct pollfd p = {fd, POLLPRI, 0};
        poll(&p, 1, static_cast<int>(left));
    }
}
    #endif

bool sendMsg(TimesyncUdpResponder::Socket fd, const UdpMsg& m, bool stamped) {
    #ifdef __linux__
    if(stamped) {
        char ctrl[CMSG_SPACE(sizeof(uint32_t))] = {};
        struct iovec iov = {const_cast<UdpMsg*>(&m), sizeof(m)};
        struct msghdr mh = {};
        mh.msg_iov = &iov;
        mh.msg_iovlen = 1;
        mh.msg_control = ctrl;
        mh.msg_controllen = sizeof(ctrl);
        struct cmsghdr* c = CMSG_FIRSTHDR(&mh);
        c->cmsg_level = SOL_SOCKET;
        c->cmsg_type = SO_TIMESTAMPING;
        c->cmsg_len = CMSG_LEN(sizeof(uint32_t));
        const uint32_t flags = SOF_TIMESTAMPING_TX_SOFTWARE;
        memcpy(CMSG_DATA(c), &flags, sizeof(flags));
        return sendmsg(fd, &mh, 0) == static_cast<ssize_t>(sizeof(m));
    }
    #else
    (void)stamped;
    #endif
    return sendDatagram(fd, &m, sizeof(m));
}

bool resolve(const std::string& name, struct sockaddr_in& out) {
    std::string host = name;
    const auto colon = host.find(':');
    if(colon != std::string::npos) {
        if(host.find(':', colon + 1) != std::string::npos) return false;  // IPv6: the firmware listens on IPv4 only
        host = host.substr(0, colon);
    }
    out = {};
    out.sin_family = AF_INET;
    out.sin_port = htons(TimesyncUdpResponder::DEVICE_PORT);
    if(inet_pton(AF_INET, host.c_str(), &out.sin_addr) == 1) return true;
    struct addrinfo hints = {};
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_DGRAM;
    struct addrinfo* res = nullptr;
    if(getaddrinfo(host.c_str(), nullptr, &hints, &res) != 0 || !res) return false;
    out.sin_addr = reinterpret_cast<struct sockaddr_in*>(res->ai_addr)->sin_addr;
    freeaddrinfo(res);
    return true;
}

}  // namespace

bool TimesyncUdpResponder::supported() {
    return true;
}

TimesyncUdpResponder::TimesyncUdpResponder(const std::string& deviceIp, uint64_t token, const void* owner) : token(token), owner(owner) {
    #ifdef _WIN32
    if(!winsockReady()) return;
    #endif
    struct sockaddr_in dev;
    if(!resolve(deviceIp, dev)) {
        logger::debug("UDP timesync: cannot resolve '{}'", deviceIp);
        return;
    }
    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if(fd == UDP_NO_SOCKET) return;
    if(connect(fd, reinterpret_cast<struct sockaddr*>(&dev), static_cast<socklen_t>(sizeof(dev))) < 0) {
        closeSocket(fd);
        fd = UDP_NO_SOCKET;
        return;
    }
    #ifdef __linux__
    const int tsFlags = SOF_TIMESTAMPING_RX_SOFTWARE | SOF_TIMESTAMPING_SOFTWARE | SOF_TIMESTAMPING_OPT_TSONLY | SOF_TIMESTAMPING_OPT_ID;
    kernelStamps = setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPING, &tsFlags, sizeof(tsFlags)) == 0;
    #elif defined(_WIN32)
    u_long nonBlocking = 1;  // as MSG_DONTWAIT on the other platforms
    ioctlsocket(fd, FIONBIO, &nonBlocking);
    #endif
    thread = std::thread([this]() { run(); });
    if(owner != nullptr) {
        std::lock_guard<std::mutex> lock(registryMtx);
        responders[owner] = this;
    }
}

TimesyncUdpResponder::TimesyncUdpResponder(int usbLinkId, uint64_t token, const void* owner) : token(token), owner(owner) {
    #ifdef DEPTHAI_ENABLE_LIBUSB
    void* lent = nullptr;
    int usbInterface = -1;
    if(XLinkGetUsbDeviceHandle(static_cast<linkId_t>(usbLinkId), &lent, &usbInterface) != X_LINK_SUCCESS) return;
    auto* handle = static_cast<libusb_device_handle*>(lent);
    struct libusb_config_descriptor* config = nullptr;
    if(libusb_get_active_config_descriptor(libusb_get_device(handle), &config) != 0) {
        XLinkReleaseUsbDeviceHandle(lent);
        return;
    }
    int ins = 0, outs = 0;
    for(int i = 0; i < config->bNumInterfaces; i++) {
        if(config->interface[i].num_altsetting < 1) continue;
        const auto& alt = config->interface[i].altsetting[0];
        if(alt.bInterfaceNumber != usbInterface) continue;
        for(int e = 0; e < alt.bNumEndpoints; e++) {
            const auto& ep = alt.endpoint[e];
            if((ep.bmAttributes & LIBUSB_TRANSFER_TYPE_MASK) != LIBUSB_TRANSFER_TYPE_BULK) continue;
            if(ep.bEndpointAddress & LIBUSB_ENDPOINT_IN) {
                if(++ins == 2) usbIn = ep.bEndpointAddress;
            } else if(++outs == 2) {
                usbOut = ep.bEndpointAddress;
            }
        }
    }
    libusb_free_config_descriptor(config);
    if(usbIn == 0 || usbOut == 0) {
        logger::debug("USB timesync: interface {} has no second bulk pair", usbInterface);
        XLinkReleaseUsbDeviceHandle(lent);
        return;
    }
    usb = handle;
    thread = std::thread([this]() { runUsb(); });
    if(owner != nullptr) {
        std::lock_guard<std::mutex> lock(registryMtx);
        responders[owner] = this;
    }
    #else
    (void)usbLinkId;
    #endif
}

TimesyncUdpResponder::~TimesyncUdpResponder() {
    if(owner != nullptr) {
        std::lock_guard<std::mutex> lock(registryMtx);
        auto it = responders.find(owner);
        if(it != responders.end() && it->second == this) responders.erase(it);
    }
    stopRequested = true;
    if(thread.joinable()) thread.join();
    if(fd != UDP_NO_SOCKET) closeSocket(fd);
    #ifdef DEPTHAI_ENABLE_LIBUSB
    if(usb != nullptr) XLinkReleaseUsbDeviceHandle(usb);
    #endif
    std::vector<Call> pending;
    {
        std::lock_guard<std::mutex> lock(rpcMtx);
        pending.swap(calls);
    }
    for(auto& c : pending) {
        if(c.done) c.done(false, 0, RpcPayload{});
    }
}

void TimesyncUdpResponder::setRpcHandler(RpcHandler handler) {
    std::lock_guard<std::mutex> lock(rpcMtx);
    rpcHandler = std::move(handler);
}

bool TimesyncUdpResponder::sendPacket(const void* packet, size_t size) {
    #ifdef DEPTHAI_ENABLE_LIBUSB
    if(usb != nullptr) {
        int n = 0;
        auto* data = static_cast<unsigned char*>(const_cast<void*>(packet));
        return libusb_bulk_transfer(static_cast<libusb_device_handle*>(usb), usbOut, data, static_cast<int>(size), &n, USB_WRITE_TIMEOUT_MS) == 0
               && n == static_cast<int>(size);
    }
    #endif
    return sendDatagram(fd, packet, size);
}

void TimesyncUdpResponder::sendCall(const Call& c) {
    UdpRpc m = {UDP_MAGIC, UDP_VERSION, UDP_RPC_CALL, token, c.id, c.method, 0, {}};
    memcpy(m.payload, c.payload.data(), sizeof(m.payload));
    sendPacket(&m, sizeof(m));
}

void TimesyncUdpResponder::call(uint16_t method, const RpcPayload& payload, std::chrono::milliseconds deadline, RpcDone done) {
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(rpcMtx);
    Call c{nextCallId++, method, payload, now + RPC_RESEND_FIRST, now + deadline, RPC_RESEND_FIRST * 2, std::move(done)};
    if(fd != UDP_NO_SOCKET || usb != nullptr) sendCall(c);
    calls.push_back(std::move(c));
}

std::chrono::steady_clock::time_point TimesyncUdpResponder::resendCalls() {
    const auto now = std::chrono::steady_clock::now();
    auto due = std::chrono::steady_clock::time_point::max();
    std::vector<RpcDone> expired;
    {
        std::lock_guard<std::mutex> lock(rpcMtx);
        for(auto it = calls.begin(); it != calls.end();) {
            if(now >= it->deadline) {
                expired.push_back(std::move(it->done));
                it = calls.erase(it);
                continue;
            }
            if(now >= it->next) {
                sendCall(*it);
                it->next = now + it->interval;
                it->interval = std::min(it->interval * 2, RPC_RESEND_MAX);
            }
            due = std::min(due, it->next);
            ++it;
        }
    }
    for(auto& done : expired) {
        if(done) done(false, 0, RpcPayload{});
    }
    return due;
}

void TimesyncUdpResponder::receiveRpc(const void* packet) {
    UdpRpc m;
    memcpy(&m, packet, sizeof(m));
    RpcPayload payload;
    memcpy(payload.data(), m.payload, payload.size());
    if(m.type == UDP_RPC_REPLY) {
        RpcDone done;
        {
            std::lock_guard<std::mutex> lock(rpcMtx);
            auto it = std::find_if(calls.begin(), calls.end(), [&](const Call& c) { return c.id == m.callId; });
            if(it == calls.end()) return;
            done = std::move(it->done);
            calls.erase(it);
        }
        if(done) done(true, m.status, payload);
        return;
    }
    RpcHandler handler;
    {
        std::lock_guard<std::mutex> lock(rpcMtx);
        for(const auto& r : replies) {
            UdpRpc cached;
            memcpy(&cached, r.data(), sizeof(cached));
            if(cached.callId != 0 && cached.callId == m.callId) {
                sendPacket(r.data(), r.size());
                return;
            }
        }
        handler = rpcHandler;
    }
    RpcPayload out{};
    UdpRpc reply = m;
    reply.type = UDP_RPC_REPLY;
    reply.status = handler ? handler(m.method, payload, out) : RPC_UNKNOWN_METHOD;
    memcpy(reply.payload, out.data(), sizeof(reply.payload));
    {
        std::lock_guard<std::mutex> lock(rpcMtx);
        memcpy(replies[nextReply++ % replies.size()].data(), &reply, sizeof(reply));
    }
    sendPacket(&reply, sizeof(reply));
}

bool TimesyncUdpResponder::ok() const {
    return (fd != UDP_NO_SOCKET || usb != nullptr) && thread.joinable();
}

uint64_t TimesyncUdpResponder::answered() const {
    return answeredCount.load();
}

void TimesyncUdpResponder::run() {
    using namespace std::chrono;
    const auto start = steady_clock::now();
    auto nextHello = start;
    bool gotReq = false;
    uint32_t txKey = 0;  // SOF_TIMESTAMPING_OPT_ID numbers the packets that request a TX stamp from 0
    UdpMsg hello = {UDP_MAGIC, UDP_VERSION, UDP_HELLO, token, 0, 0, 0, 0, 0, 0};
    SpinWindow spin(fd);
    while(!stopRequested) {
        auto now = steady_clock::now();
        if(!gotReq && now >= nextHello) {
            if(!sendMsg(fd, hello, false) && errno == ECONNREFUSED) sendMsg(fd, hello, false);
            nextHello =
                now + (now - start < HELLO_FAST_FOR ? duration_cast<steady_clock::duration>(HELLO_FAST) : duration_cast<steady_clock::duration>(HELLO_SLOW));
        }
        int timeoutMs = 100;
        if(!gotReq) timeoutMs = static_cast<int>(std::max<int64_t>(0, duration_cast<milliseconds>(nextHello - now).count()));
        const auto callDue = resendCalls();
        if(callDue != steady_clock::time_point::max()) {
            timeoutMs = std::min(timeoutMs, static_cast<int>(std::max<int64_t>(0, duration_cast<milliseconds>(callDue - now).count() + 1)));
        }
        const bool spinNow = spin.before(now, timeoutMs);
    #ifdef _WIN32
        WSAPOLLFD p = {fd, POLLIN, 0};
        if(spin.wait([&](int ms) { return WSAPoll(&p, 1, ms); }, spinNow, timeoutMs) <= 0) continue;
    #else
        struct pollfd p = {fd, POLLIN, 0};
        if(spin.wait([&](int ms) { return poll(&p, 1, ms); }, spinNow, timeoutMs) <= 0) continue;
    #endif
    #ifdef __linux__
        if(!(p.revents & POLLIN)) {
            int err = 0;
            socklen_t len = sizeof(err);
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);  // clears a pending ICMP error, else poll returns at once
            uint32_t stale = 0;
            if(kernelStamps) txStamp(fd, txKey, 0, stale);  // only a late TX stamp is pending: drop it
            continue;
        }
    #endif
        UdpMsg m;
    #ifdef _WIN32
        const int r = recv(fd, reinterpret_cast<char*>(&m), static_cast<int>(sizeof(m)), 0);
    #else
        char ctrl[512];
        struct iovec iov = {&m, sizeof(m)};
        struct msghdr mh = {};
        mh.msg_iov = &iov;
        mh.msg_iovlen = 1;
        mh.msg_control = ctrl;
        mh.msg_controllen = sizeof(ctrl);
        const ssize_t r = recvmsg(fd, &mh, MSG_DONTWAIT);
    #endif
        const int64_t t2app = steadyNs();
        if(r != static_cast<decltype(r)>(sizeof(m)) || m.magic != UDP_MAGIC || m.version != UDP_VERSION || m.token != token) continue;
        if(m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY) {
            receiveRpc(&m);
            continue;
        }
        if(m.type != UDP_REQ) continue;
        gotReq = true;
        spin.request(steady_clock::time_point(duration_cast<steady_clock::duration>(nanoseconds(t2app))));

        int64_t t2 = t2app;
        uint32_t flags = 0;
    #ifdef __linux__
        int64_t wall = 0;
        if(kernelStamps) {
            wall = realtimeMinusSteady();
            const int64_t t2k = cmsgStamp(&mh);
            if(t2k) {
                t2 = t2k - wall;
                flags = UDP_FLAG_KERNEL_STAMPS;
            } else {
                flags = UDP_FLAG_INVALID;
            }
        }
    #endif
        UdpMsg resp = m;
        resp.type = UDP_RESP;
        resp.t2 = t2;
        resp.t3 = 0;
        resp.flags = 0;
        const int64_t t3app = steadyNs();
        const bool stamped = (flags & UDP_FLAG_KERNEL_STAMPS) != 0;
        if(!sendMsg(fd, resp, stamped)) continue;
        int64_t t3 = t3app;
    #ifdef __linux__
        if(stamped) {
            uint32_t key = 0;
            const int64_t t3k = txStamp(fd, txKey, 20, key);
            txKey = t3k ? key + 1 : txKey + 1;
            if(t3k && std::llabs(realtimeMinusSteady() - wall) < 1000) {
                t3 = t3k - wall;
            } else {
                flags |= UDP_FLAG_INVALID;
            }
        }
    #endif
        UdpMsg fup = m;
        fup.type = UDP_FUP;
        fup.t2 = t2;
        fup.t3 = t3;
        fup.flags = flags;
        sendMsg(fd, fup, false);
        answeredCount++;
    }
}

void TimesyncUdpResponder::runUsb() {
    #ifdef DEPTHAI_ENABLE_LIBUSB
    using namespace std::chrono;
    auto* handle = static_cast<libusb_device_handle*>(usb);
    const auto start = steady_clock::now();
    auto nextHello = start;
    bool gotReq = false;
    const UdpMsg hello = {UDP_MAGIC, UDP_VERSION, UDP_HELLO, token, 0, 0, 0, 0, 0, 0};
    unsigned char buf[1024];  // a whole SuperSpeed packet: a read never overflows
    while(!stopRequested) {
        auto now = steady_clock::now();
        if(!gotReq && now >= nextHello) {
            sendPacket(&hello, sizeof(hello));
            now = steady_clock::now();
            nextHello =
                now
                + (now - start < HELLO_FAST_FOR ? duration_cast<steady_clock::duration>(USB_HELLO_FAST) : duration_cast<steady_clock::duration>(HELLO_SLOW));
        }
        int64_t timeoutMs = 100;
        if(!gotReq) timeoutMs = duration_cast<milliseconds>(nextHello - now).count();
        const auto callDue = resendCalls();
        if(callDue != steady_clock::time_point::max()) timeoutMs = std::min<int64_t>(timeoutMs, duration_cast<milliseconds>(callDue - now).count() + 1);
        int n = 0;
        const int r = libusb_bulk_transfer(handle, usbIn, buf, sizeof(buf), &n, static_cast<unsigned int>(std::max<int64_t>(timeoutMs, 1)));
        const int64_t t2 = steadyNs();
        if(r != 0 && !(r == LIBUSB_ERROR_TIMEOUT && n > 0)) {
            if(r == LIBUSB_ERROR_TIMEOUT) continue;
            logger::debug("USB timesync side channel stops: {}", libusb_error_name(r));
            break;  // the device or its link is gone (XLink keeps the handle open until the destructor gives it back)
        }
        UdpMsg m;
        if(n != static_cast<int>(sizeof(m))) continue;
        memcpy(&m, buf, sizeof(m));
        if(m.magic != UDP_MAGIC || m.version != UDP_VERSION || m.token != token) continue;
        if(m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY) {
            receiveRpc(&m);
            continue;
        }
        if(m.type != UDP_REQ) continue;
        gotReq = true;
        UdpMsg resp = m;
        resp.type = UDP_RESP;
        resp.t2 = t2;
        resp.t3 = 0;
        resp.flags = 0;
        const int64_t t3 = steadyNs();
        if(!sendPacket(&resp, sizeof(resp))) continue;
        UdpMsg fup = m;
        fup.type = UDP_FUP;
        fup.t2 = t2;
        fup.t3 = t3;
        fup.flags = 0;
        sendPacket(&fup, sizeof(fup));
        answeredCount++;
    }
    #endif
}

PtpGroup::Setup PtpGroup::setUp(const std::vector<const void*>& devices, bool automatic) {
    Setup setup;
    const auto replies = callAll(devices, dai_ptp::QUERY, std::vector<TimesyncUdpResponder::RpcPayload>(devices.size()), PTP_CALL_DEADLINE);
    std::vector<dai_ptp::Info> info(devices.size());
    size_t osFrames = 0, os = 0;
    for(size_t i = 0; i < devices.size(); i++) {
        if(!replies[i] || replies[i]->first != dai_ptp::OK) {
            logger::warn("PTP frame sync: a device cannot start PTP (older firmware), cameras without a frame sync mode keep AUTO");
            return setup;
        }
        memcpy(&info[i], replies[i]->second.data(), sizeof(info[i]));
        if(info[i].os != dai_ptp::OS_OFF) ++os;
        if(info[i].os == dai_ptp::OS_FRAMES) ++osFrames;
    }
    if(osFrames == devices.size()) {
        setup.ok = true;  // the OS runs PTP on all of them
        return setup;
    }
    if(os > 0) {
        logger::warn("PTP frame sync: the OS runs PTP (for frames) on {} ({}) of {} devices; enable it for frames on all of them or on none",
                     os,
                     osFrames,
                     devices.size());
        return setup;
    }
    size_t master = 0;
    for(size_t i = 0; i < devices.size(); i++) {
        if(info[i].role == dai_ptp::MASTER && info[i].state != dai_ptp::FAILED) {
            master = i;
            break;
        }
    }
    std::vector<TimesyncUdpResponder::RpcPayload> starts(devices.size());
    for(size_t i = 0; i < devices.size(); i++) {
        dai_ptp::Start start{};
        start.role = i == master ? dai_ptp::MASTER : dai_ptp::SLAVE;
        start.domain = PTP_DOMAIN;
        memcpy(start.masterMac, info[master].mac, sizeof(start.masterMac));
        memcpy(starts[i].data(), &start, sizeof(start));
    }
    const auto started = callAll(devices, dai_ptp::START, starts, PTP_CALL_DEADLINE);
    for(size_t i = 0; i < devices.size(); i++) {
        if(!started[i] || started[i]->first != dai_ptp::OK) {
            logger::warn("PTP frame sync: {} could not start PTP", macString(info[i].mac));
            return setup;
        }
        if(i != master) setup.slaves.push_back(devices[i]);
    }
    if(automatic) {
        const auto alone = waitPtp(setup.slaves, PTP_REACH_TIMEOUT, [](const dai_ptp::Info& i) { return i.offsetNs >= 0; }, [] { return false; });
        if(!alone.empty()) {
            logger::warn(
                "PTP frame sync: {} of {} devices do not hear the PTP master {}, for example because of a router between them. FrameSyncMode::TIME_DAI skips "
                "this check",
                alone.size(),
                devices.size(),
                macString(info[master].mac));
            callAll(devices, dai_ptp::START, std::vector<TimesyncUdpResponder::RpcPayload>(devices.size()), PTP_CALL_DEADLINE);  // role NONE
            return {};
        }
    }
    logger::info("PTP frame sync: depthai PTP, master {}, {} slaves, domain {}", macString(info[master].mac), setup.slaves.size(), PTP_DOMAIN);
    setup.ok = true;
    return setup;
}

void SyncStartGroup::begin(const void* pipeline, const std::vector<std::pair<const void*, uint16_t>>& devices, const std::vector<const void*>& ptpSlaves) {
    end(pipeline);
    std::vector<std::pair<const void*, uint16_t>> candidates;  // with cameras and a UDP timesync
    for(const auto& d : devices) {
        if(d.second > 0 && withResponder(d.first, [](TimesyncUdpResponder&) {})) candidates.push_back(d);
    }
    if(candidates.size() < 2) return;
    auto group = std::make_shared<SyncStartGroup>();
    group->generation = ++lastGeneration;
    group->ptpSlaves = ptpSlaves;
    std::mutex armMtx;
    std::condition_variable armCv;
    size_t pending = 0;
    std::vector<uint8_t> armed(candidates.size(), 0);
    for(size_t i = 0; i < candidates.size(); i++) {
        const sync_start::Arm arm{group->generation, candidates[i].second};
        TimesyncUdpResponder::RpcPayload payload{};
        memcpy(payload.data(), &arm, sizeof(arm));
        {
            std::lock_guard<std::mutex> lock(armMtx);
            ++pending;
        }
        const bool sent = withResponder(candidates[i].first, [&, i](TimesyncUdpResponder& responder) {
            const auto deadline = responder.answered() > 0 ? SYNC_ARM_DEADLINE : SYNC_ARM_SILENT_DEADLINE;
            responder.call(sync_start::ARM, payload, deadline, [&, i](bool replied, uint16_t status, const TimesyncUdpResponder::RpcPayload&) {
                std::lock_guard<std::mutex> lock(armMtx);
                armed[i] = replied && status == sync_start::OK;
                --pending;
                armCv.notify_all();
            });
        });
        if(!sent) {
            std::lock_guard<std::mutex> lock(armMtx);
            --pending;
        }
    }
    {
        std::unique_lock<std::mutex> lock(armMtx);
        armCv.wait(lock, [&] { return pending == 0; });
    }
    for(size_t i = 0; i < candidates.size(); i++) {
        if(armed[i]) group->members.push_back({candidates[i].first, candidates[i].second});
    }
    if(group->members.size() < candidates.size()) {
        logger::warn("Synchronized start: {} of {} devices armed, the others start on their own", group->members.size(), candidates.size());
    }
    if(group->members.empty()) return;
    const std::weak_ptr<SyncStartGroup> weak = group;
    for(size_t i = 0; i < group->members.size(); i++) {
        withResponder(group->members[i].device, [&weak, i](TimesyncUdpResponder& responder) {
            responder.setRpcHandler([weak, i](uint16_t method, const TimesyncUdpResponder::RpcPayload& in, TimesyncUdpResponder::RpcPayload&) -> uint16_t {
                if(method != sync_start::READY && method != sync_start::COUNTING) return TimesyncUdpResponder::RPC_UNKNOWN_METHOD;
                const auto g = weak.lock();
                if(!g) return sync_start::STALE;
                if(method == sync_start::COUNTING) {
                    sync_start::Counting counting;
                    memcpy(&counting, in.data(), sizeof(counting));
                    std::lock_guard<std::mutex> lock(g->mtx);
                    if(counting.generation != g->generation) return sync_start::STALE;
                    g->members[i].countingNs = counting.fromHostNs;
                    g->members[i].steadyNs = counting.steadyHostNs;
                    g->members[i].holdNs = counting.holdHostNs;
                    g->cv.notify_all();
                    return sync_start::OK;
                }
                sync_start::Ready ready;
                memcpy(&ready, in.data(), sizeof(ready));
                std::lock_guard<std::mutex> lock(g->mtx);
                if(ready.generation != g->generation) return sync_start::STALE;
                g->members[i].ready = true;
                g->members[i].gridMilliFps = ready.gridMilliFps;
                g->members[i].ptpMinusHostNs = ready.ptpMinusHostNs;
                g->members[i].leadNs = ready.leadNs;
                g->cv.notify_all();
                return sync_start::OK;
            });
        });
    }
    group->thread = std::thread([g = group.get()]() { g->coordinate(); });
    std::lock_guard<std::mutex> lock(registryMtx);
    groups[pipeline] = std::move(group);
}

void SyncStartGroup::coordinate() {
    using namespace std::chrono;
    int64_t startNs = 0;
    int64_t milliFps = 0;  // rate whose grid boundaries every camera shares
    std::vector<const void*> targets;
    {
        std::unique_lock<std::mutex> lock(mtx);
        const bool allReady = cv.wait_for(
            lock, SYNC_READY_TIMEOUT, [&] { return stopping || std::all_of(members.begin(), members.end(), [](const Member& m) { return m.ready; }); });
        if(stopping) return;
        if(!allReady) logger::warn("Synchronized start: not every device reported its cameras ready, starting the others");
    }
    if(!ptpSlaves.empty()) {
        const bool locked = waitPtp(
                                ptpSlaves,
                                PTP_LOCK_TIMEOUT,
                                [](const dai_ptp::Info& info) { return info.state == dai_ptp::LOCKED; },
                                [this] {
                                    std::lock_guard<std::mutex> lock(mtx);
                                    return stopping;
                                })
                                .empty();
        if(!locked) logger::warn("Synchronized start: not every PTP slave is locked to its master, starting anyway");
    }
    {
        std::lock_guard<std::mutex> lock(mtx);
        if(stopping) return;
        int64_t leadNs = duration_cast<nanoseconds>(SYNC_DEFAULT_LEAD).count();
        const Member* ptpRef = nullptr;
        const auto isPtpSlave = [this](const Member& m) { return std::find(ptpSlaves.begin(), ptpSlaves.end(), m.device) != ptpSlaves.end(); };
        for(const auto& m : members) {
            targets.push_back(m.device);
            leadNs = std::max(leadNs, m.leadNs);
            if(m.ready && m.gridMilliFps > 0) milliFps = std::gcd(milliFps, m.gridMilliFps);
            if(m.ready && m.ptpMinusHostNs != 0 && (ptpRef == nullptr || (isPtpSlave(*ptpRef) && !isPtpSlave(m)))) ptpRef = &m;
        }
        startNs = steadyNs() + leadNs + duration_cast<nanoseconds>(SYNC_START_MARGIN).count();
        if(milliFps >= 1000) {
            const int64_t ptpMinusHostNs = ptpRef != nullptr ? ptpRef->ptpMinusHostNs : 0;
            startNs = gridBoundaryAtOrAfter(startNs + ptpMinusHostNs, milliFps) - ptpMinusHostNs;
        } else if(milliFps > 0) {
            logger::warn("Synchronized start: the cameras' frame rates share no frame boundary within a second, the start is not on one");
        }
    }
    const sync_start::StartAt at{generation, startNs};
    TimesyncUdpResponder::RpcPayload payload{};
    memcpy(payload.data(), &at, sizeof(at));
    const uint32_t gen = generation;
    for(const void* device : targets) {
        withResponder(device, [&](TimesyncUdpResponder& responder) {
            responder.call(
                sync_start::START_AT, payload, SYNC_START_DEADLINE, [gen](bool replied, uint16_t status, const TimesyncUdpResponder::RpcPayload& reply) {
                    if(!replied) {
                        logger::warn("Synchronized start {}: a device did not confirm the start time", gen);
                    } else if(status == sync_start::LATE) {
                        int64_t lateNs = 0;
                        memcpy(&lateNs, reply.data(), sizeof(lateNs));
                        logger::warn("Synchronized start {}: a device got the start time {:.1f} ms late", gen, lateNs / 1e6);
                    }
                });
        });
    }
    logger::debug("Synchronized start {}: {} devices stream on at host {} ns", gen, targets.size(), startNs);
    countFrom(startNs, milliFps);
}

void SyncStartGroup::countFrom(int64_t startNs, int64_t milliFps) {
    using namespace std::chrono;
    sync_start::CountFrom from{generation, startNs};  // later than the start if a camera lost its first frames
    std::vector<const void*> targets;
    bool allCount = true;
    int64_t laterNs = 0;  // 0 = every camera has a frame at the start
    const int64_t sameNs = duration_cast<nanoseconds>(SYNC_SAME_START).count();
    {
        const auto counting = [](const Member& m) { return m.countingNs != 0; };
        const auto silent = [](const Member& m) { return m.ready && m.leadNs == 0; };  // never sends COUNTING
        std::unique_lock<std::mutex> lock(mtx);
        if(std::all_of(members.begin(), members.end(), silent)) return;
        cv.wait_for(lock, SYNC_FRAMES_TIMEOUT, [&] { return stopping || std::any_of(members.begin(), members.end(), counting); });
        const bool all = cv.wait_for(lock, SYNC_COUNTING_TIMEOUT, [&] {
            return stopping || std::all_of(members.begin(), members.end(), [&](const Member& m) { return counting(m) || silent(m); });
        });
        if(stopping) return;
        if(!all) logger::warn("Synchronized start: not every device has frames of all its cameras, the others begin without it");
        int64_t holdNs = std::numeric_limits<int64_t>::max();
        int64_t allSteadyNs = startNs;
        bool later = false;
        for(const auto& m : members) {
            if(silent(m)) {
                allCount = false;
                continue;
            }
            targets.push_back(m.device);
            if(!counting(m)) continue;
            allSteadyNs = std::max(allSteadyNs, m.steadyNs);
            later = later || m.countingNs - startNs > sameNs;
            holdNs = std::min(holdNs, m.holdNs);
        }
        const int64_t nowNs = steadyNs();
        if(nowNs + duration_cast<nanoseconds>(SYNC_COUNT_MARGIN).count() > holdNs) {
            later = true;
            allSteadyNs = std::max(allSteadyNs, nowNs + duration_cast<nanoseconds>(SYNC_COUNT_DELAY).count());
        }
        if(later) laterNs = allSteadyNs - startNs;
    }
    if(laterNs > 0) {
        from.fromHostNs =
            startNs + (milliFps >= 1000 ? gridBoundaryAtOrAfter(laterNs - sameNs, milliFps) : laterNs);  // cameras with other rates have frames there too
        const double laterMs = (from.fromHostNs - startNs) / 1e6;
        if(allCount) {
            logger::info("Synchronized start {}: the frames count from {:.1f} ms after the start", generation, laterMs);
        } else {
            logger::warn(
                "Synchronized start {}: the frames count from {:.1f} ms after the start, but an RVC2 device counts from the start", generation, laterMs);
        }
    }
    TimesyncUdpResponder::RpcPayload payload{};
    memcpy(payload.data(), &from, sizeof(from));
    for(const void* device : targets) {
        withResponder(device, [&](TimesyncUdpResponder& responder) {
            responder.call(sync_start::COUNT_FROM,
                           payload,
                           SYNC_START_DEADLINE,
                           [gen = generation](bool replied, uint16_t status, const TimesyncUdpResponder::RpcPayload&) {
                               if(!replied || status != sync_start::OK)
                                   logger::warn("Synchronized start {}: a device did not count its frames from the common time", gen);
                           });
        });
    }
}

void SyncStartGroup::end(const void* pipeline) {
    std::shared_ptr<SyncStartGroup> group;
    {
        std::lock_guard<std::mutex> lock(registryMtx);
        auto it = groups.find(pipeline);
        if(it == groups.end()) return;
        group = std::move(it->second);
        groups.erase(it);
    }
}

SyncStartGroup::~SyncStartGroup() {
    {
        std::lock_guard<std::mutex> lock(mtx);
        stopping = true;
    }
    cv.notify_all();
    if(thread.joinable()) thread.join();
    for(auto& m : members) withResponder(m.device, [](TimesyncUdpResponder& responder) { responder.setRpcHandler(nullptr); });
}

#else

bool TimesyncUdpResponder::supported() {
    return false;
}
TimesyncUdpResponder::TimesyncUdpResponder(const std::string&, uint64_t token, const void* owner) : token(token), owner(owner) {}
TimesyncUdpResponder::TimesyncUdpResponder(int, uint64_t token, const void* owner) : token(token), owner(owner) {}
TimesyncUdpResponder::~TimesyncUdpResponder() = default;
bool TimesyncUdpResponder::ok() const {
    return false;
}
uint64_t TimesyncUdpResponder::answered() const {
    return 0;
}
void TimesyncUdpResponder::setRpcHandler(RpcHandler) {}
void TimesyncUdpResponder::call(uint16_t, const RpcPayload&, std::chrono::milliseconds, RpcDone done) {
    if(done) done(false, 0, RpcPayload{});
}
void TimesyncUdpResponder::run() {}
PtpGroup::Setup PtpGroup::setUp(const std::vector<const void*>&, bool) {
    return {};
}
void SyncStartGroup::begin(const void*, const std::vector<std::pair<const void*, uint16_t>>&, const std::vector<const void*>&) {}
void SyncStartGroup::end(const void*) {}
SyncStartGroup::~SyncStartGroup() = default;

#endif

}  // namespace dai
