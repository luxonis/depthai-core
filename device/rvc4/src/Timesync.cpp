#include "Timesync.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <vector>

static int MvNanosToTimespec(struct timespec* ts, const int64_t ns) {
    if(!ts) {
        return -1;
    }
    ts->tv_sec = ns / 1000000000;
    ts->tv_nsec = ns - ts->tv_sec * 1000000000;

    return 0;
}
static int MvTimespecToNanos(int64_t* ns, const struct timespec* currentTime) {
    if(currentTime && ns) {
        *ns = (int64_t)currentTime->tv_sec * 1000000000;
        *ns += currentTime->tv_nsec;
        return 0;
    } else {
        return -1;
    }
}
static int MvGetTimestamp(struct timespec* currentTime) {
    using namespace std::chrono;
    auto d = steady_clock::now().time_since_epoch();
    currentTime->tv_sec = duration_cast<seconds>(d).count();
    currentTime->tv_nsec = duration_cast<nanoseconds>(d).count() % 1000000000;
    return 0;
}
#define TOD_NANOSECONDS_PER_SECOND (uint32_t)1000000000
static uint32_t _Timespec_Add_to(struct timespec* time, const struct timespec* add) {
    uint32_t seconds = add->tv_sec;

    time->tv_sec += add->tv_sec;
    time->tv_nsec += add->tv_nsec;

    while(time->tv_nsec >= TOD_NANOSECONDS_PER_SECOND) {
        time->tv_nsec -= TOD_NANOSECONDS_PER_SECOND;
        time->tv_sec++;
        seconds++;
    }

    return seconds;
}
static void _Timespec_Subtract(const struct timespec* start, const struct timespec* end, struct timespec* result) {
    if(end->tv_nsec < start->tv_nsec) {
        result->tv_sec = end->tv_sec - start->tv_sec - 1;
        result->tv_nsec = (TOD_NANOSECONDS_PER_SECOND - start->tv_nsec) + end->tv_nsec;
    } else {
        result->tv_sec = end->tv_sec - start->tv_sec;
        result->tv_nsec = end->tv_nsec - start->tv_nsec;
    }
}
static void _Timespec_Divide_by_integer(const struct timespec* time, uint32_t iterations, struct timespec* result) {
    uint64_t t;

    t = time->tv_sec;
    t *= TOD_NANOSECONDS_PER_SECOND;
    t += time->tv_nsec;

    t /= iterations;

    result->tv_sec = t / TOD_NANOSECONDS_PER_SECOND;
    result->tv_nsec = t % TOD_NANOSECONDS_PER_SECOND;
}

#include <sys/param.h>

#include <cstring>
#include <mutex>

#include "XLink/XLink.h"

#ifdef TARGET_DEVICE_RVC4
    #include <arpa/inet.h>
    #include <fcntl.h>
    #include <linux/errqueue.h>
    #include <linux/net_tstamp.h>
    #include <netinet/in.h>
    #include <poll.h>
    #include <pthread.h>
    #include <sched.h>
    #include <sys/socket.h>
    #include <sys/time.h>
    #include <unistd.h>

    #include <cerrno>
    #include <cstdio>
    #include <deque>
    #include <string>

    #include "utilities/ClockOffset.hpp"
    #include "utilities/TimesyncEstimator.hpp"

namespace {

constexpr uint32_t UDP_MAGIC = 0x55535444;  // "DTSU"
constexpr uint16_t UDP_VERSION = 3;
enum UdpMsgType : uint16_t { UDP_HELLO = 1, UDP_REQ = 2, UDP_RESP = 3, UDP_FUP = 4, UDP_RPC_CALL = 5, UDP_RPC_REPLY = 6 };
constexpr uint32_t UDP_FLAG_KERNEL_STAMPS = 1;  // FUP: t2/t3 are kernel stamps (else application stamps)
constexpr uint32_t UDP_FLAG_INVALID = 2;        // FUP: the host could not stamp this exchange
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
static_assert(sizeof(UdpMsg) == 56, "wire format, keep in sync with depthai-core TimesyncUdp");
static_assert(sizeof(UdpRpc) == sizeof(UdpMsg), "one packet size on the socket");
constexpr auto RPC_DEADLINE = std::chrono::seconds(10);

constexpr int TIMESYNC_CPU = 4;                      // exchange thread: a gold core the firmware keeps busy
constexpr int QOS_CPUS[] = {0, 1, 2, TIMESYNC_CPU};  // + the cores msm-irqbalance places the eth0 interrupt on
constexpr int QOS_RESUME_LATENCY_US = 100;           // below every C4 exit latency (1.3-1.9 ms); WFI (1 us) stays
constexpr int FAST_EXCHANGES = 200;                  // connect burst: 1 s at 200 Hz while the link is still idle
constexpr auto FAST_PERIOD = std::chrono::milliseconds(5);
constexpr auto PERIOD = std::chrono::milliseconds(50);  // then 20 Hz
constexpr auto HELLO_WAIT = std::chrono::milliseconds(500);
constexpr auto REPLY_TIMEOUT = std::chrono::milliseconds(100);
constexpr int BUSY_POLL_US = 300;  // the reply usually lands within one round trip (0.1-0.5 ms)
constexpr auto START_TIMEOUT = std::chrono::seconds(1);  // no exchange completes: back to XLink
constexpr auto FAIL_TIMEOUT = std::chrono::seconds(5);   // no exchange for this long once running: back to XLink
constexpr auto RETRY_PERIOD = std::chrono::seconds(1);   // on XLink: between two attempts to get back to UDP

std::mutex udpLineMutex;
bool udpLineValid = false;
TimesyncEstimator::Line udpLine;
struct sockaddr_in udpHost = {};  // the host that sent the hello, kept for the retries: it stops its hellos at the first request
uint64_t udpSeq = 0;              // numbers the exchanges across runs: a late reply to an earlier run never matches

int64_t clockNs(clockid_t id) {
    struct timespec ts;
    clock_gettime(id, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

int64_t realtimeMinusQtimer() {
    int64_t best = INT64_MAX, off = 0;
    for(int i = 0; i < 3; i++) {
        const int64_t q0 = qtimerNowNs();
        const int64_t r = clockNs(CLOCK_REALTIME);
        const int64_t q1 = qtimerNowNs();
        if(q1 - q0 < best) {
            best = q1 - q0;
            off = r - (q0 + (q1 - q0) / 2);
        }
    }
    return off;
}

int64_t realtimeMinusMonotonic() {
    const int64_t m0 = clockNs(CLOCK_MONOTONIC);
    const int64_t r = clockNs(CLOCK_REALTIME);
    const int64_t m1 = clockNs(CLOCK_MONOTONIC);
    return r - (m0 + (m1 - m0) / 2);
}

int64_t steadyMinusQtimer() {
    int64_t best = INT64_MAX, off = 0;
    for(int i = 0; i < 3; i++) {
        const int64_t q0 = qtimerNowNs();
        const int64_t m = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        const int64_t q1 = qtimerNowNs();
        if(q1 - q0 < best) {
            best = q1 - q0;
            off = m - (q0 + (q1 - q0) / 2);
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

bool sendStamped(int fd, const UdpMsg& m) {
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

int64_t txStamp(int fd, uint32_t minKey, int timeoutMs, uint32_t& key) {
    const int64_t deadline = clockNs(CLOCK_MONOTONIC) + timeoutMs * 1000000LL;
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
        const int64_t left = (deadline - clockNs(CLOCK_MONOTONIC)) / 1000000LL;
        if(left <= 0) return 0;
        struct pollfd p = {fd, POLLPRI, 0};
        poll(&p, 1, static_cast<int>(left));
    }
}

ssize_t recvStamped(int fd, UdpMsg& m, struct sockaddr_in* from, int64_t& stamp, bool block = false) {
    char ctrl[512];
    struct iovec iov = {&m, sizeof(m)};
    struct msghdr mh = {};
    mh.msg_name = from;
    mh.msg_namelen = from ? sizeof(*from) : 0;
    mh.msg_iov = &iov;
    mh.msg_iovlen = 1;
    mh.msg_control = ctrl;
    mh.msg_controllen = sizeof(ctrl);
    const ssize_t r = recvmsg(fd, &mh, block ? 0 : MSG_DONTWAIT);
    stamp = r >= 0 ? cmsgStamp(&mh) : 0;
    return r;
}

struct Rpc {
    struct Call {
        UdpRpc msg;
        std::chrono::steady_clock::time_point next, deadline;
        std::chrono::milliseconds interval;
    };
    std::mutex mtx;
    std::function<bool(const void*, size_t)> sendPacket;  // the running fast path's (UDP socket or USB side channel)
    uint64_t token = 0;
    uint32_t nextId = 1;
    std::vector<Call> calls;
    std::vector<std::function<uint16_t(uint16_t, const Timesync::RpcPayload&, Timesync::RpcPayload&)>> handlers;
    std::array<UdpRpc, 16> replies{};  // the last replies sent, by call id (0 = empty)
    size_t nextReply = 0;
};
Rpc& rpc() {
    static Rpc r;
    return r;
}

void rpcReceive(const UdpMsg& raw) {
    UdpRpc m;
    memcpy(&m, &raw, sizeof(m));
    auto& r = rpc();
    if(m.type == UDP_RPC_REPLY) {
        std::lock_guard<std::mutex> lock(r.mtx);
        r.calls.erase(std::remove_if(r.calls.begin(), r.calls.end(), [&](const Rpc::Call& c) { return c.msg.callId == m.callId; }), r.calls.end());
        return;
    }
    std::vector<std::function<uint16_t(uint16_t, const Timesync::RpcPayload&, Timesync::RpcPayload&)>> handlers;
    std::function<bool(const void*, size_t)> sendPacket;
    UdpRpc again = {};
    {
        std::lock_guard<std::mutex> lock(r.mtx);
        sendPacket = r.sendPacket;
        for(const auto& done : r.replies) {
            if(done.callId != 0 && done.callId == m.callId) again = done;
        }
        if(again.callId == 0) handlers = r.handlers;
    }
    if(again.callId != 0) {  // a repeated call: the cached reply again
        if(sendPacket) sendPacket(&again, sizeof(again));
        return;
    }
    Timesync::RpcPayload in, out{};
    memcpy(in.data(), m.payload, in.size());
    UdpRpc reply = m;
    reply.type = UDP_RPC_REPLY;
    reply.status = Timesync::RPC_UNKNOWN_METHOD;
    for(const auto& handler : handlers) {
        reply.status = handler(m.method, in, out);
        if(reply.status != Timesync::RPC_UNKNOWN_METHOD) break;
    }
    memcpy(reply.payload, out.data(), out.size());
    {
        std::lock_guard<std::mutex> lock(r.mtx);
        r.replies[r.nextReply++ % r.replies.size()] = reply;
    }
    if(sendPacket) sendPacket(&reply, sizeof(reply));
}

std::chrono::steady_clock::time_point rpcResend() {
    using namespace std::chrono;
    auto& r = rpc();
    std::vector<UdpRpc> resend;
    std::function<bool(const void*, size_t)> sendPacket;
    auto due = steady_clock::time_point::max();
    {
        std::lock_guard<std::mutex> lock(r.mtx);
        sendPacket = r.sendPacket;
        const auto now = steady_clock::now();
        for(auto it = r.calls.begin(); it != r.calls.end();) {
            if(now >= it->deadline) {
                printf("Timesync | RPC call %u (method %u) not answered\n", it->msg.callId, it->msg.method);
                it = r.calls.erase(it);
                continue;
            }
            if(now >= it->next) {
                resend.push_back(it->msg);
                it->next = now + it->interval;
                it->interval = std::min(it->interval * 2, milliseconds(50));
            }
            due = std::min(due, it->next);
            ++it;
        }
    }
    for(const auto& m : resend) {
        if(sendPacket) sendPacket(&m, sizeof(m));
    }
    return due;
}

struct RpcSession {
    RpcSession(std::function<bool(const void*, size_t)> sendPacket, uint64_t token) {
        std::lock_guard<std::mutex> lock(rpc().mtx);
        rpc().sendPacket = std::move(sendPacket);
        rpc().token = token;
    }
    ~RpcSession() {
        std::lock_guard<std::mutex> lock(rpc().mtx);
        rpc().sendPacket = nullptr;
        rpc().calls.clear();
    }
    RpcSession(const RpcSession&) = delete;
    RpcSession& operator=(const RpcSession&) = delete;
};

class UsbSide {
    std::mutex mtx;
    std::condition_variable cv;
    std::deque<std::pair<UdpMsg, int64_t>> inbox;
    int fdIn = -1;

   public:
    bool open() {
        std::lock_guard<std::mutex> lock(mtx);
        if(fdIn >= 0) return true;
        const int in = ::open("/dev/usb-ffs/device/ep3", O_WRONLY | O_CLOEXEC);
        const int out = ::open("/dev/usb-ffs/device/ep4", O_RDONLY | O_CLOEXEC);
        if(in < 0 || out < 0) {
            if(in >= 0) close(in);
            if(out >= 0) close(out);
            return false;
        }
        fdIn = in;
        std::thread([this, out]() {
            char buf[1024];  // a whole SuperSpeed packet
            for(;;) {
                const ssize_t n = read(out, buf, sizeof(buf));
                const int64_t stamp = qtimerNowNs();
                if(n < 0) {  // the host is gone or reset the endpoint
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                if(n != static_cast<ssize_t>(sizeof(UdpMsg))) continue;
                UdpMsg m;
                memcpy(&m, buf, sizeof(m));
                std::lock_guard<std::mutex> lock(mtx);
                if(inbox.size() >= 64) inbox.pop_front();
                inbox.emplace_back(m, stamp);
                cv.notify_all();
            }
        }).detach();
        return true;
    }
    bool write(const void* packet, size_t size) {
        return ::write(fdIn, packet, size) == static_cast<ssize_t>(size);
    }
    bool next(UdpMsg& m, int64_t& stamp, std::chrono::steady_clock::time_point deadline) {
        std::unique_lock<std::mutex> lock(mtx);
        if(!cv.wait_until(lock, deadline, [this] { return !inbox.empty(); })) return false;
        m = inbox.front().first;
        stamp = inbox.front().second;
        inbox.pop_front();
        return true;
    }
};
UsbSide& usbSide() {
    static UsbSide s;
    return s;
}

bool writeFile(const std::string& path, const std::string& value) {
    const int fd = open(path.c_str(), O_WRONLY | O_CLOEXEC);
    if(fd < 0) return false;
    const bool ok = write(fd, value.data(), value.size()) == static_cast<ssize_t>(value.size());
    close(fd);
    return ok;
}

std::string readFile(const std::string& path) {
    char buf[64] = {};
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
    if(fd < 0) return {};
    const ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    std::string v(buf, n > 0 ? static_cast<size_t>(n) : 0);
    while(!v.empty() && (v.back() == '\n' || v.back() == ' ')) v.pop_back();
    return v;
}

class CpuHold {
    std::vector<std::pair<std::string, std::string>> restore;

   public:
    CpuHold() {
        cpu_set_t set;
        CPU_ZERO(&set);
        CPU_SET(TIMESYNC_CPU, &set);
        if(pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0) printf("Timesync | could not pin to CPU%d\n", TIMESYNC_CPU);
        for(int cpu : QOS_CPUS) {
            const std::string path = "/sys/devices/system/cpu/cpu" + std::to_string(cpu) + "/power/pm_qos_resume_latency_us";
            std::string old = readFile(path);
            if(old.empty() || !writeFile(path, std::to_string(QOS_RESUME_LATENCY_US))) continue;
            if(old == std::to_string(QOS_RESUME_LATENCY_US)) old = "0";
            restore.emplace_back(path, old);
        }
    }
    ~CpuHold() {
        for(const auto& r : restore) writeFile(r.first, r.second);
    }
    CpuHold(const CpuHold&) = delete;
    CpuHold& operator=(const CpuHold&) = delete;
};

}  // namespace
#endif

static std::mutex defaultSyncOffsetMutex;
static struct timespec timesyncDefaultSynchronizedOffset = {};
static struct timespec& defaultSyncOffset = timesyncDefaultSynchronizedOffset;
static int timesyncInstanceCounter = 0;
static int& instanceCounter = timesyncInstanceCounter;

constexpr bool Timesync::PRINT_DEBUG = false;
std::atomic<int> Timesync::instanceCounter{0};

struct timespec Timesync::getDefaultSynchronizedOffset() {
    struct timespec ret;
#ifdef TARGET_DEVICE_RVC4
    {
        std::lock_guard<std::mutex> lock(udpLineMutex);
        if(udpLineValid) {
            const int64_t q = qtimerNowNs();
            const int64_t steady = q + steadyMinusQtimer();
            MvNanosToTimespec(&ret, q + udpLine.at(q) - steady);
            return ret;
        }
    }
#endif
    std::lock_guard<std::mutex> lock(defaultSyncOffsetMutex);
    ret.tv_sec = defaultSyncOffset.tv_sec;
    ret.tv_nsec = defaultSyncOffset.tv_nsec;
    return ret;
}
bool Timesync::qtimerToHost(int64_t qtimerNs, int64_t& hostNs) {
#ifdef TARGET_DEVICE_RVC4
    std::lock_guard<std::mutex> lock(udpLineMutex);
    if(!udpLineValid) return false;
    hostNs = qtimerNs + udpLine.at(qtimerNs);
    return true;
#else
    (void)qtimerNs;
    (void)hostNs;
    return false;
#endif
}

void Timesync::addRpcHandler(std::function<uint16_t(uint16_t method, const RpcPayload& in, RpcPayload& out)> handler) {
#ifdef TARGET_DEVICE_RVC4
    std::lock_guard<std::mutex> lock(rpc().mtx);
    rpc().handlers.push_back(std::move(handler));
#else
    (void)handler;
#endif
}

bool Timesync::callHost(uint16_t method, const RpcPayload& payload) {
#ifdef TARGET_DEVICE_RVC4
    using namespace std::chrono;
    auto& r = rpc();
    std::function<bool(const void*, size_t)> sendPacket;
    Rpc::Call c;
    {
        std::lock_guard<std::mutex> lock(r.mtx);
        if(!r.sendPacket) return false;
        sendPacket = r.sendPacket;
        c.msg = {UDP_MAGIC, UDP_VERSION, UDP_RPC_CALL, r.token, r.nextId++, method, 0, {}};
        memcpy(c.msg.payload, payload.data(), payload.size());
        const auto now = steady_clock::now();
        c.interval = milliseconds(2);
        c.next = now + c.interval;
        c.interval *= 2;
        c.deadline = now + RPC_DEADLINE;
        r.calls.push_back(c);
    }
    sendPacket(&c.msg, sizeof(c.msg));
    return true;
#else
    (void)method;
    (void)payload;
    return false;
#endif
}

void Timesync::setUdpToken(uint64_t token) {
    udpToken = token;
}

bool Timesync::setUsbToken(uint64_t token) {
#ifdef TARGET_DEVICE_RVC4
    if(!usbSide().open()) return false;
    usbToken = token;
    return true;
#else
    (void)token;
    return false;
#endif
}

struct timespec Timesync::getDefaultSynchronizedTimestamp() {
    timespec ts;
    MvGetTimestamp(&ts);
    auto offset = getDefaultSynchronizedOffset();
    _Timespec_Add_to(&ts, &offset);
    return ts;
}

Timesync::Timesync(std::string name) : streamName(name) {
    instanceNum = instanceCounter++;

    impl = DEFAULT;
}

Timesync::Timesync(std::string name, Implementation implementation) : streamName(name), impl(implementation) {
    instanceNum = instanceCounter++;
}

void Timesync::updateSyncOffsetNanos(uint64_t offsetNanos) {
    struct timespec offset;
    MvNanosToTimespec(&offset, offsetNanos);
    updateSyncOffset(offset);
}

void Timesync::updateSyncOffset(struct timespec offset) {
    {
        std::lock_guard<std::mutex> lock(synchronizedOffsetMutex);
        synchronizedOffset = offset;
    }

    if(instanceNum == 0) {
        std::lock_guard<std::mutex> lock(defaultSyncOffsetMutex);
        defaultSyncOffset.tv_nsec = offset.tv_nsec;
        defaultSyncOffset.tv_sec = offset.tv_sec;
    }

    if(callback) {
        callback(offset);
    }
}

void Timesync::startSyncWait(std::chrono::milliseconds period, int numSamples, bool random) {
    startSync(period, numSamples, random);
    {
        std::unique_lock<std::mutex> lock(syncMtx);
        syncCv.wait(lock, [this]() { return firstSyncComplete.load(); });
    }
}

void Timesync::startSync(std::chrono::milliseconds period, int numSamples, bool random) {
    if(callback == nullptr) {
        printf("Timesync | Callback not set\n");
    }

    syncPeriod = period;
    syncNumSamples = numSamples;
    syncRandom = random;

    if(thread.joinable()) return;

    thread = std::thread([this]() {
        using namespace std::chrono;
        using namespace std::chrono_literals;

        if(syncRandom) std::srand(std::time(nullptr));

        streamId_t streamId = XLinkOpenStream(0, streamName.c_str(), 128);
        std::thread udpRetry;

#ifdef TARGET_DEVICE_RVC4
        if(impl == DEFAULT && udpToken.load() != 0) {
            if(runUdp(false)) return;  // ran until the thread was stopped
            printf("Timesync | UDP fast path not available, using XLink\n");
            udpRetry = std::thread([this]() {  // UDP takes over again once the host answers
                while(!runUdp(true) && threadRunning) std::this_thread::sleep_for(RETRY_PERIOD);
            });
        } else if(impl == DEFAULT && usbToken.load() != 0) {
            if(runUsb()) return;  // ran until the thread was stopped
            {
                std::lock_guard<std::mutex> lock(udpLineMutex);
                udpLineValid = false;
            }
            printf("Timesync | USB side channel not available, using XLink\n");
        }
#endif

        struct timespec* pTDevice1 = (struct timespec*)malloc(sizeof(struct timespec));
        assert(pTDevice1 != nullptr);

        struct timespec tDevice2;  // device times
        struct timespec tHost;     // host timestamp

        streamPacketDesc_t* pPacket = nullptr;

        bool isFirst = true;

        constexpr double NANO_RATIO = 1000000000.0;

        struct TimeSyncSample {
            struct timespec offset;
            struct timespec latency;
        };
        std::vector<TimeSyncSample> samples;
        auto xlinkNs = [](const XLinkTimespec& t) { return static_cast<int64_t>(t.tv_sec) * 1000000000LL + static_cast<int64_t>(t.tv_nsec); };

        // TODO(themarpe) - perhaps expose
        time_offset = 0.0f;
        time_skew = 0.0;
        sequence = 0;
        filter_alpha = 0;
        filter_beta = 0;
        high_rtt_count = 0;
        high_deviation_count = 0;

        filter_alpha_initial = 0.05f;
        filter_beta_initial = 0.05f;
        filter_alpha_final = 0.003f;
        filter_beta_final = 0.003f;

        convergence_window = 10;  // original 500

        max_rtt_sample = 10;
        max_deviation_sample = 10;
        max_cons_high_rtt = 10;
        max_cons_high_deviation = 10;

        while(threadRunning) {
            const int NUM_SAMPLES = syncNumSamples.load();
            const auto SLEEP_BETWEEN_SYNC = syncPeriod.load();
            const bool RANDOM = syncRandom.load();
            const auto getSleepBetweenSamples = [RANDOM, this]() {
                if(impl == MAVLINK) {
                    if(RANDOM) return milliseconds(std::rand() % 40 + 10);
                    return milliseconds(50);
                } else {
                    if(RANDOM) return milliseconds(std::rand() % 400 + 100);
                    return milliseconds(500);
                }
            };  // 100-500ms

            int64_t hostNs = 0;
            if(NUM_SAMPLES > 0 && !qtimerToHost(0, hostNs)) {  // a UDP line holds the offset instead
                samples.resize(NUM_SAMPLES);
                int numValid = 0;

                for(int i = 0; i < NUM_SAMPLES; i++) {
                    auto t1 = steady_clock::now();
                    MvGetTimestamp(pTDevice1);
                    XLinkError_t ret;
                    XLinkTimespec tSend = {};  // when the request's header went out
                    ret = XLinkWriteData_(streamId, reinterpret_cast<uint8_t*>(pTDevice1), sizeof(*pTDevice1), &tSend);
                    if(ret != X_LINK_SUCCESS) {
                        break;
                    }
                    ret = XLinkReadData(streamId, &pPacket);
                    if(ret != X_LINK_SUCCESS) {
                        break;
                    }
                    MvGetTimestamp(&tDevice2);
                    auto t2 = steady_clock::now();
                    assert(pPacket->length == (sizeof(struct timespec)));
                    memcpy(&tHost, pPacket->data, sizeof(tHost));
                    const XLinkTimespec tReplySent = pPacket->tRemoteSent, tReplyIn = pPacket->tReceived;
                    XLinkReleaseData(streamId);

                    int64_t ts1, now_ns, tc1;
                    MvTimespecToNanos(&ts1, pTDevice1);
                    MvTimespecToNanos(&now_ns, &tDevice2);
                    MvTimespecToNanos(&tc1, &tHost);

                    struct timespec rtt;
                    _Timespec_Subtract(pTDevice1, &tDevice2, &rtt);

                    struct timespec latency;
                    _Timespec_Divide_by_integer(&rtt, 2, &latency);

                    if(impl == DEFAULT) {
                        const int64_t d1 = xlinkNs(tSend), h3 = xlinkNs(tReplySent), d4 = xlinkNs(tReplyIn);
                        int64_t h2;
                        MvTimespecToNanos(&h2, &tHost);
                        const int64_t rttNs = (d4 - d1) - (h3 - h2);
                        struct timespec offset = {};
                        MvNanosToTimespec(&offset, h3 - d4 + rttNs / 2);

                        if(isFirst) {
                            double ts = ((int64_t)offset.tv_sec) + offset.tv_nsec / NANO_RATIO;

                            updateSyncOffset(offset);

                            {
                                std::unique_lock<std::mutex> lock(syncMtx);
                                firstSyncComplete = true;
                            }
                            syncCv.notify_all();

                            break;
                        }

                        samples[i].offset = offset;
                        MvNanosToTimespec(&samples[i].latency, rttNs);  // the round trip, for the selection below
                        numValid = i + 1;

                    } else if(impl == MAVLINK) {
                        struct timespec toffset = {};
                        _Timespec_Subtract(&tDevice2, &tHost, &toffset);
                        _Timespec_Add_to(&toffset, &latency);
                        int64_t offset;
                        MvTimespecToNanos(&offset, &toffset);

                        add_timesync_observation(offset, now_ns - ts1, tc1);
                        printf("Added timesync observation, RTT: %llds %lldns, converged: %d, diff: %lldms\n",
                               static_cast<long long>(rtt.tv_sec),
                               static_cast<long long>(rtt.tv_nsec),
                               sync_converged(),
                               static_cast<long long>(duration_cast<milliseconds>(t2 - t1).count()));

                        if(sync_converged() && isFirst) {
                            isFirst = false;

                            {
                                std::unique_lock<std::mutex> lock(syncMtx);
                                firstSyncComplete = true;
                            }
                            syncCv.notify_all();
                        }
                    }

                    std::this_thread::sleep_for(getSleepBetweenSamples());
                }

                if(impl == DEFAULT) {
                    if(isFirst) {
                        isFirst = false;
                        continue;
                    }

                    if(numValid > 0) {
                        auto tsToNs = [](const struct timespec& ts) -> int64_t { return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec; };
                        const auto end = samples.begin() + numValid;
                        const auto best = samples.begin() + std::min(numValid, 3);
                        std::partial_sort(samples.begin(), best, end, [&](const auto& l, const auto& r) { return tsToNs(l.latency) < tsToNs(r.latency); });
                        const auto median = samples.begin() + (best - samples.begin()) / 2;
                        std::nth_element(samples.begin(), median, best, [&](const auto& l, const auto& r) { return tsToNs(l.offset) < tsToNs(r.offset); });
                        updateSyncOffset(median->offset);
                    }
                } else if(impl == MEDIAN) {
                    if(isFirst) {
                        isFirst = false;
                        continue;
                    }

                    std::nth_element(
                        samples.begin(), samples.begin() + samples.size() / 2, samples.end(), [](const TimeSyncSample& lhs, const TimeSyncSample& rhs) -> bool {
                            return lhs.offset.tv_sec < rhs.offset.tv_sec || (lhs.offset.tv_sec == rhs.offset.tv_sec && lhs.offset.tv_nsec < rhs.offset.tv_nsec);
                        });

                    updateSyncOffset((samples.begin() + samples.size() / 2)->offset);
                }
            }

            std::this_thread::sleep_for(SLEEP_BETWEEN_SYNC);
        }
        if(udpRetry.joinable()) udpRetry.join();
    });
}

void Timesync::setSyncCallback(std::function<void(const struct timespec&)> cb) {
    callback = cb;
}

struct timespec Timesync::getSyncOffset() const {
    std::lock_guard<std::mutex> lock(synchronizedOffsetMutex);
    return synchronizedOffset;
}

struct timespec Timesync::getSyncTime() const {
    struct timespec syncTime, offset;
    MvGetTimestamp(&syncTime);
    {
        std::lock_guard<std::mutex> lock(synchronizedOffsetMutex);
        offset = synchronizedOffset;
    }
    _Timespec_Add_to(&syncTime, &offset);
    return syncTime;
}

void Timesync::add_timesync_observation(int64_t offset_ns, uint64_t rtt_ns, uint64_t remote_time_ns) {
    uint64_t deviation = llabs(int64_t(time_offset) - offset_ns);

    if(rtt_ns < max_rtt_sample * 1000000ULL) {  // Only use samples with low RTT
        if(sync_converged() && (deviation > max_deviation_sample * 1000000ULL)) {
            high_deviation_count++;

            if(high_deviation_count > max_cons_high_deviation) {
                printf("TM: Time jump detected. Resetting time synchroniser.");

                reset_filter();
            }
        } else {
            if(!sync_converged()) {
                float progress = static_cast<float>(sequence) / convergence_window;
                float p = 1.0f - expf(0.5f * (1.0f - 1.0f / (1.0f - progress)));
                filter_alpha = p * filter_alpha_final + (1.0f - p) * filter_alpha_initial;
                filter_beta = p * filter_beta_final + (1.0f - p) * filter_beta_initial;
            } else {
                filter_alpha = filter_alpha_final;
                filter_beta = filter_beta_final;
            }

            add_sample(offset_ns);

            updateSyncOffsetNanos(sync_converged() ? time_offset : 0);

            sequence++;

            high_deviation_count = 0;

            high_rtt_count = 0;
        }
    } else {
        high_rtt_count++;

        if(high_rtt_count > max_cons_high_rtt) {
            printf("TM: RTT too high for timesync: %0.2f ms.", rtt_ns / 1000000.0);

            high_rtt_count = 0;
        }
    }

    // TODO(themarpe) - if needed or logging
    // // Publish timesync status
    // auto timesync_status = mavros_msgs::msg::TimesyncStatus();
    // timesync_status.header.stamp = node->now();
    // timesync_status.remote_timestamp_ns = remote_time_ns;
    // timesync_status.observed_offset_ns = offset_ns;
    // timesync_status.estimated_offset_ns = time_offset;
    // timesync_status.round_trip_time_ms = static_cast<float>(rtt_ns / 1000000.0);
}

void Timesync::add_sample(int64_t offset_ns) {  // See https://en.wikipedia.org/wiki/Exponential_smoothing#Double_exponential_smoothing
    double time_offset_prev = time_offset;

    if(sequence == 0) {  // First offset sample
        time_offset = offset_ns;
    } else {
        time_offset = filter_alpha * offset_ns + (1.0 - filter_alpha) * (time_offset + time_skew);

        time_skew = filter_beta * (time_offset - time_offset_prev) + (1.0 - filter_beta) * time_skew;
    }
}

void Timesync::reset_filter() {
    sequence = 0;
    time_offset = 0.0;
    time_skew = 0.0;
    filter_alpha = filter_alpha_initial;
    filter_beta = filter_beta_initial;
    high_deviation_count = 0;
    high_rtt_count = 0;
}

inline bool Timesync::sync_converged() {
    return sequence >= uint32_t(convergence_window);
}

uint64_t Timesync::get_monotonic_now(void) {
    struct timespec spec;
    MvGetTimestamp(&spec);
    return spec.tv_sec * 1000000000ULL + spec.tv_nsec;
}

#ifdef TARGET_DEVICE_RVC4
bool Timesync::runUdp(bool retry) {
    using namespace std::chrono;
    const uint64_t token = udpToken.load();
    const int fd = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if(fd < 0) return false;
    struct Closer {
        int fd;
        ~Closer() {
            close(fd);
        }
    } closer{fd};
    struct sockaddr_in addr = {};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(TIMESYNC_UDP_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if(bind(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) < 0) {
        if(!retry) printf("Timesync | UDP bind to port %d failed: %s\n", TIMESYNC_UDP_PORT, strerror(errno));
        return false;
    }
    const int prio = 7;
    if(setsockopt(fd, SOL_SOCKET, SO_PRIORITY, &prio, sizeof(prio)) < 0) printf("Timesync | SO_PRIORITY %d failed: %s\n", prio, strerror(errno));
    const int tsFlags = SOF_TIMESTAMPING_RX_SOFTWARE | SOF_TIMESTAMPING_SOFTWARE | SOF_TIMESTAMPING_OPT_TSONLY | SOF_TIMESTAMPING_OPT_ID;
    if(setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPING, &tsFlags, sizeof(tsFlags)) < 0) {
        if(!retry) printf("Timesync | SO_TIMESTAMPING failed: %s\n", strerror(errno));
        return false;
    }
    const int busyPoll = BUSY_POLL_US;
    if(setsockopt(fd, SOL_SOCKET, SO_BUSY_POLL, &busyPoll, sizeof(busyPoll)) < 0) printf("Timesync | SO_BUSY_POLL failed: %s\n", strerror(errno));

    bool haveHost = false;
    const auto helloDeadline = steady_clock::now() + HELLO_WAIT;
    while(!haveHost && threadRunning && (retry || steady_clock::now() < helloDeadline)) {
        if(retry && udpHost.sin_port != 0 && syncNumSamples.load() > 0) {  // only a reply shows that the host is back
            const UdpMsg req = {UDP_MAGIC, UDP_VERSION, UDP_REQ, token, ++udpSeq, 0, 0, 0, 0, 0};
            sendto(fd, &req, sizeof(req), 0, reinterpret_cast<struct sockaddr*>(&udpHost), sizeof(udpHost));
        }
        struct pollfd p = {fd, POLLIN, 0};
        const auto left = retry ? HELLO_WAIT : duration_cast<milliseconds>(helloDeadline - steady_clock::now());
        if(poll(&p, 1, static_cast<int>(std::max<int64_t>(left.count(), 1))) <= 0) continue;
        UdpMsg m;
        int64_t stamp = 0;
        struct sockaddr_in from = {};
        if(recvStamped(fd, m, &from, stamp) == static_cast<ssize_t>(sizeof(m)) && m.magic == UDP_MAGIC && m.version == UDP_VERSION && m.token == token
           && (m.type == UDP_HELLO || m.type == UDP_RESP)) {
            udpHost = from;
            haveHost = !retry || m.type == UDP_RESP;
        }
    }
    if(!haveHost) {
        if(!retry) printf("Timesync | no UDP hello from the host\n");
        return false;
    }
    if(connect(fd, reinterpret_cast<struct sockaddr*>(&udpHost), sizeof(udpHost)) < 0) return false;
    RpcSession rpcSession([fd](const void* p, size_t n) { return ::send(fd, p, n, 0) == static_cast<ssize_t>(n); }, token);

    CpuHold hold;
    TimesyncEstimator est;
    uint32_t txKey = 0;  // SOF_TIMESTAMPING_OPT_ID numbers the packets that request a TX stamp from 0
    int exchanges = 0;
    bool anyOk = false;
    const auto start = steady_clock::now();
    auto lastOk = start;
    auto next = start;
    while(threadRunning) {
        if(syncNumSamples.load() <= 0) {  // timesync disabled by the host: keep the last line
            std::this_thread::sleep_for(milliseconds(100));
            next = steady_clock::now();
            lastOk = next;
            continue;
        }
        for(;;) {
            const auto due = std::min(next, rpcResend());
            const auto now = steady_clock::now();
            if(now >= next || !threadRunning) break;
            struct pollfd p = {fd, POLLIN, 0};
            const int waitMs = static_cast<int>(duration_cast<milliseconds>(due - now).count()) + 1;
            if(poll(&p, 1, waitMs) <= 0) continue;
            if(!(p.revents & POLLIN)) {  // only a socket error or a late TX stamp: clear it, or poll returns at once
                int err = 0;
                socklen_t len = sizeof(err);
                getsockopt(fd, SOL_SOCKET, SO_ERROR, &err, &len);
                uint32_t stale = 0;
                txStamp(fd, txKey, 0, stale);
                continue;
            }
            UdpMsg m;
            int64_t stamp = 0;
            if(recvStamped(fd, m, nullptr, stamp) == static_cast<ssize_t>(sizeof(m)) && m.magic == UDP_MAGIC && m.version == UDP_VERSION
               && m.token == token && (m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY)) {
                rpcReceive(m);
            }
        }
        next += exchanges++ < FAST_EXCHANGES ? FAST_PERIOD : PERIOD;
        if(next < steady_clock::now()) next = steady_clock::now();

        const int64_t wall0 = realtimeMinusMonotonic();
        const UdpMsg req = {UDP_MAGIC, UDP_VERSION, UDP_REQ, token, ++udpSeq, 0, 0, 0, 0, 0};
        const bool reqSent = sendStamped(fd, req);
        int64_t t1k = 0, t2 = 0, t3 = 0, t4k = 0;
        uint32_t flags = 0;
        int got = reqSent ? 0 : -1;
        const auto replyDeadline = steady_clock::now() + REPLY_TIMEOUT;
        while(got >= 0 && got != 3 && threadRunning) {
            const auto left = duration_cast<microseconds>(replyDeadline - steady_clock::now()).count();
            if(left <= 0) break;
            struct timeval tv = {static_cast<time_t>(left / 1000000), static_cast<suseconds_t>(left % 1000000)};
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
            UdpMsg m;
            int64_t stamp = 0;
            if(recvStamped(fd, m, nullptr, stamp, true) != static_cast<ssize_t>(sizeof(m))) continue;
            if(m.magic != UDP_MAGIC || m.version != UDP_VERSION || m.token != token) continue;
            if(m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY) {
                rpcReceive(m);
                continue;
            }
            if(m.seq != udpSeq) continue;
            if(m.type == UDP_RESP) {
                t2 = m.t2;
                t4k = stamp;
                got |= 1;
            } else if(m.type == UDP_FUP) {
                t3 = m.t3;
                flags = m.flags;
                got |= 2;
            }
        }
        if(reqSent) {
            uint32_t key = 0;
            t1k = txStamp(fd, txKey, 20, key);
            txKey = t1k ? key + 1 : txKey + 1;
        }
        const bool ok = got == 3 && t1k && t4k && !(flags & UDP_FLAG_INVALID) && std::llabs(realtimeMinusMonotonic() - wall0) < 1000;
        const auto now = steady_clock::now();
        if(!ok) {
            if(now - lastOk > (anyOk ? duration_cast<steady_clock::duration>(FAIL_TIMEOUT) : duration_cast<steady_clock::duration>(START_TIMEOUT))) {
                if(anyOk || !retry) printf("Timesync | no UDP timesync reply for %lld ms\n", (long long)duration_cast<milliseconds>(now - lastOk).count());
                std::lock_guard<std::mutex> lock(udpLineMutex);
                udpLineValid = false;
                return false;
            }
            continue;
        }
        lastOk = now;
        if(retry && !anyOk) printf("Timesync | UDP fast path available again\n");
        anyOk = true;
        const int64_t rq = realtimeMinusQtimer();
        const int64_t t1 = t1k - rq, t4 = t4k - rq;
        if(!est.add(t1, t2, t3, t4)) continue;
        const auto line = *est.line();
        {
            std::lock_guard<std::mutex> lock(udpLineMutex);
            udpLine = line;
            udpLineValid = true;
        }
        struct timespec offset;
        MvNanosToTimespec(&offset, line.at(qtimerNowNs()) - steadyMinusQtimer());
        updateSyncOffset(offset);
        if(!firstSyncComplete) {
            {
                std::unique_lock<std::mutex> lock(syncMtx);
                firstSyncComplete = true;
            }
            syncCv.notify_all();
        }
    }
    return true;
}

bool Timesync::runUsb() {
    using namespace std::chrono;
    auto& usb = usbSide();
    const uint64_t token = usbToken.load();
    const auto valid = [token](const UdpMsg& m) { return m.magic == UDP_MAGIC && m.version == UDP_VERSION && m.token == token; };

    UdpMsg m;
    int64_t stamp = 0;
    bool haveHost = false;
    const auto helloDeadline = steady_clock::now() + HELLO_WAIT;
    while(!haveHost && threadRunning && usb.next(m, stamp, helloDeadline)) haveHost = valid(m) && m.type == UDP_HELLO;
    if(!haveHost) {
        printf("Timesync | no USB side channel hello from the host\n");
        return false;
    }
    RpcSession rpcSession([&usb](const void* p, size_t n) { return usb.write(p, n); }, token);

    CpuHold hold;
    TimesyncEstimator est;
    constexpr int64_t USB_SIDE_CHANNEL_SKEW_NS = 10000;
    uint64_t seq = 0;
    int exchanges = 0;
    bool anyOk = false;
    const auto start = steady_clock::now();
    auto lastOk = start;
    auto next = start;
    while(threadRunning) {
        if(syncNumSamples.load() <= 0) {  // timesync disabled by the host: keep the last line
            std::this_thread::sleep_for(milliseconds(100));
            next = steady_clock::now();
            lastOk = next;
            continue;
        }
        for(;;) {
            const auto due = std::min(next, rpcResend());
            if(steady_clock::now() >= next || !threadRunning) break;
            if(usb.next(m, stamp, due) && valid(m) && (m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY)) rpcReceive(m);
        }
        next += exchanges++ < FAST_EXCHANGES ? FAST_PERIOD : PERIOD;
        if(next < steady_clock::now()) next = steady_clock::now();

        const UdpMsg req = {UDP_MAGIC, UDP_VERSION, UDP_REQ, token, ++seq, 0, 0, 0, 0, 0};
        const int64_t t1 = qtimerNowNs();
        int64_t t2 = 0, t3 = 0, t4 = 0;
        uint32_t flags = 0;
        int got = usb.write(&req, sizeof(req)) ? 0 : -1;
        const auto replyDeadline = steady_clock::now() + REPLY_TIMEOUT;
        while(got >= 0 && got != 3 && threadRunning && usb.next(m, stamp, replyDeadline)) {
            if(!valid(m)) continue;
            if(m.type == UDP_RPC_CALL || m.type == UDP_RPC_REPLY) {
                rpcReceive(m);
                continue;
            }
            if(m.seq != seq) continue;
            if(m.type == UDP_RESP) {
                t2 = m.t2;
                t4 = stamp;
                got |= 1;
            } else if(m.type == UDP_FUP) {
                t3 = m.t3;
                flags = m.flags;
                got |= 2;
            }
        }
        const auto now = steady_clock::now();
        if(got != 3 || (flags & UDP_FLAG_INVALID)) {
            if(now - lastOk > (anyOk ? duration_cast<steady_clock::duration>(FAIL_TIMEOUT) : duration_cast<steady_clock::duration>(START_TIMEOUT))) {
                printf("Timesync | no USB side channel reply for %lld ms\n", (long long)duration_cast<milliseconds>(now - lastOk).count());
                return false;
            }
            continue;
        }
        lastOk = now;
        anyOk = true;
        if(!est.add(t1, t2 + USB_SIDE_CHANNEL_SKEW_NS, t3 + USB_SIDE_CHANNEL_SKEW_NS, t4)) continue;
        const auto line = *est.line();
        {
            std::lock_guard<std::mutex> lock(udpLineMutex);
            udpLine = line;
            udpLineValid = true;
        }
        struct timespec offset;
        MvNanosToTimespec(&offset, line.at(qtimerNowNs()) - steadyMinusQtimer());
        updateSyncOffset(offset);
        if(!firstSyncComplete) {
            {
                std::unique_lock<std::mutex> lock(syncMtx);
                firstSyncComplete = true;
            }
            syncCv.notify_all();
        }
    }
    return true;
}
#endif
