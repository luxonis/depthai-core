#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace dai {

class TimesyncUdpResponder {
   public:
    static constexpr int DEVICE_PORT = 11493;
#ifdef _WIN32
    using Socket = std::uintptr_t;  // SOCKET
#else
    using Socket = int;
#endif
    using RpcPayload = std::array<uint8_t, 32>;
    static constexpr uint16_t RPC_UNKNOWN_METHOD = 0xffff;
    using RpcHandler = std::function<uint16_t(uint16_t method, const RpcPayload& in, RpcPayload& out)>;
    using RpcDone = std::function<void(bool replied, uint16_t status, const RpcPayload& reply)>;

    static bool supported();

    TimesyncUdpResponder(const std::string& deviceIp, uint64_t token, const void* owner = nullptr);
    TimesyncUdpResponder(int usbLinkId, uint64_t token, const void* owner = nullptr);
    ~TimesyncUdpResponder();
    TimesyncUdpResponder(const TimesyncUdpResponder&) = delete;
    TimesyncUdpResponder& operator=(const TimesyncUdpResponder&) = delete;

    bool ok() const;
    uint64_t answered() const;

    void setRpcHandler(RpcHandler handler);
    void call(uint16_t method, const RpcPayload& payload, std::chrono::milliseconds deadline, RpcDone done);

   private:
    struct Call {
        uint32_t id;
        uint16_t method;
        RpcPayload payload;
        std::chrono::steady_clock::time_point next, deadline;
        std::chrono::milliseconds interval;
        RpcDone done;
    };

    void run();
    void runUsb();
    bool sendPacket(const void* packet, size_t size);
    void sendCall(const Call& c);
    void receiveRpc(const void* packet);
    std::chrono::steady_clock::time_point resendCalls();

    Socket fd = static_cast<Socket>(-1);  // none: -1, INVALID_SOCKET on Windows
    void* usb = nullptr;                  // libusb_device_handle of the side channel (instead of the socket), borrowed from XLink
    uint8_t usbIn = 0, usbOut = 0;
    uint64_t token;
    const void* owner;
    bool kernelStamps = false;
    std::atomic<bool> stopRequested{false};
    std::atomic<uint64_t> answeredCount{0};
    std::mutex rpcMtx;
    RpcHandler rpcHandler;
    std::vector<Call> calls;
    uint32_t nextCallId = 1;
    std::array<std::array<uint8_t, 56>, 16> replies{};  // the last replies sent (call id at offset 16, 0 = empty)
    size_t nextReply = 0;
    std::thread thread;
};

class PtpGroup {
   public:
    struct Setup {
        bool ok = false;                  // PTP runs on every device
        std::vector<const void*> slaves;  // depthai's PTP slaves: the synchronized start waits until they are locked
    };
    static Setup setUp(const std::vector<const void*>& devices, bool automatic);  // automatic: only if the devices reach each other, else it stops PTP again
};

class SyncStartGroup {
   public:
    static void begin(const void* pipeline, const std::vector<std::pair<const void*, uint16_t>>& devices, const std::vector<const void*>& ptpSlaves = {});
    static void end(const void* pipeline);

    ~SyncStartGroup();

   private:
    struct Member {
        const void* device;  // its responder is looked up for every use: a reconnect or close replaces it
        uint16_t cameras;
        bool ready = false;
        int64_t gridMilliFps = 0;    // rate (mHz) whose frame grid boundaries all its cameras share
        int64_t ptpMinusHostNs = 0;  // its TIME_PTP cameras: PTP time - host time, 0 = none
        int64_t leadNs = 0;          // its cameras need the start time this long before it, 0 = firmware without COUNTING (RVC2)
        int64_t countingNs = 0;      // all its cameras have a frame at this time, 0 = not known yet
        int64_t steadyNs = 0;        // and from this one on all their frames
        int64_t holdNs = 0;          // it holds these frames until then
    };
    void coordinate();
    void countFrom(int64_t startNs, int64_t milliFps);

    uint32_t generation = 0;
    std::mutex mtx;
    std::condition_variable cv;
    bool stopping = false;
    std::vector<Member> members;
    std::vector<const void*> ptpSlaves;
    std::thread thread;
};

}  // namespace dai
