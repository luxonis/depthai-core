#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <future>
#include <thread>
#include <vector>

#include "device/TimesyncUdp.hpp"

#ifdef _WIN32
    #include <winsock2.h>
    #include <ws2tcpip.h>
#else
    #include <arpa/inet.h>
    #include <netinet/in.h>
    #include <poll.h>
    #include <sys/socket.h>
    #include <unistd.h>
#endif

namespace {

using dai::TimesyncUdpResponder;
using namespace std::chrono_literals;

// The packets of src/device/TimesyncUdp.cpp, as the firmware sends and reads them
constexpr uint32_t UDP_MAGIC = 0x55535444;
constexpr uint16_t UDP_VERSION = 3;
enum UdpMsgType : uint16_t { UDP_HELLO = 1, UDP_REQ = 2, UDP_RESP = 3, UDP_FUP = 4, UDP_RPC_CALL = 5, UDP_RPC_REPLY = 6 };
#pragma pack(push, 1)
struct UdpMsg {
    uint32_t magic;
    uint16_t version;
    uint16_t type;
    uint64_t token;
    uint64_t seq;
    int64_t t2;
    int64_t t3;
    uint32_t flags;
    uint32_t reserved;
    int64_t reserved2;
};
struct UdpRpc {
    uint32_t magic;
    uint16_t version;
    uint16_t type;
    uint64_t token;
    uint32_t callId;
    uint16_t method;
    uint16_t status;
    uint8_t payload[32];
};
#pragma pack(pop)
static_assert(sizeof(UdpMsg) == 56 && sizeof(UdpRpc) == 56, "wire format");

constexpr uint64_t TEST_TOKEN = 0x1122334455667788;

int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct CallResult {
    bool replied;
    uint16_t status;
    uint8_t first;
};

// The device's end: a UDP socket on 127.0.0.1 at the device port, answering whoever sent the last packet
class FakeDevice {
   public:
    explicit FakeDevice(uint32_t address = INADDR_LOOPBACK) {
#ifdef _WIN32
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
#endif
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        struct sockaddr_in a = {};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(TimesyncUdpResponder::DEVICE_PORT));
        a.sin_addr.s_addr = htonl(address);
        bound = fd != NO_SOCKET && bind(fd, reinterpret_cast<struct sockaddr*>(&a), static_cast<socklen_t>(sizeof(a))) == 0;
    }
    ~FakeDevice() {
#ifdef _WIN32
        if(fd != NO_SOCKET) closesocket(fd);
        WSACleanup();
#else
        if(fd != NO_SOCKET) close(fd);
#endif
    }
    FakeDevice(const FakeDevice&) = delete;
    FakeDevice& operator=(const FakeDevice&) = delete;

    // The next packet of this type within the timeout; packets of other types (HELLOs still in flight) are skipped
    template <typename Packet>
    bool receive(Packet& out, uint16_t type, std::chrono::milliseconds timeout) {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while(true) {
            const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now()).count();
            if(left <= 0) return false;
#ifdef _WIN32
            WSAPOLLFD p = {fd, POLLIN, 0};
            if(WSAPoll(&p, 1, static_cast<int>(left)) <= 0) continue;
#else
            struct pollfd p = {fd, POLLIN, 0};
            if(poll(&p, 1, static_cast<int>(left)) <= 0) continue;
#endif
            char packet[64];
            socklen_t len = sizeof(peer);
            const auto n = recvfrom(fd, packet, static_cast<int>(sizeof(packet)), 0, reinterpret_cast<struct sockaddr*>(&peer), &len);
            if(n != static_cast<decltype(n)>(sizeof(out))) continue;
            memcpy(&out, packet, sizeof(out));
            if(out.magic == UDP_MAGIC && out.version == UDP_VERSION && out.type == type) return true;
        }
    }
    template <typename Packet>
    void send(const Packet& packet) {
        sendto(fd,
               reinterpret_cast<const char*>(&packet),
               static_cast<int>(sizeof(packet)),
               0,
               reinterpret_cast<const struct sockaddr*>(&peer),
               static_cast<socklen_t>(sizeof(peer)));
    }

    bool bound = false;

   private:
    static constexpr auto NO_SOCKET = static_cast<TimesyncUdpResponder::Socket>(-1);
    TimesyncUdpResponder::Socket fd = NO_SOCKET;
    struct sockaddr_in peer = {};
};

enum SyncStartMethod : uint16_t { ARM = 1, READY = 2, START_AT = 3, COUNTING = 4, COUNT_FROM = 5 };
#pragma pack(push, 1)
struct Ready {
    uint32_t generation;
    uint16_t cameras;
    int64_t gridMilliFps;
    int64_t ptpMinusHostNs;
    int64_t leadNs;
};
struct Counting {
    uint32_t generation;
    int64_t fromHostNs;
    int64_t steadyHostNs;
    int64_t holdHostNs;
};
struct Time {
    uint32_t generation;
    int64_t hostNs;
};
struct PtpInfo {
    uint8_t os, role, state, domain, mac[6], masterMac[6];
    int64_t offsetNs;  // -1 = the slave got nothing from its master
};
#pragma pack(pop)
constexpr uint16_t PTP_START = 17;
constexpr uint8_t PTP_NONE = 0, PTP_MASTER = 1, PTP_SLAVE = 2;

// Confirms the host's calls up to this one, returns its time
Time confirmCall(FakeDevice& device, uint16_t method, std::chrono::milliseconds timeout = 2000ms) {
    UdpRpc call{};
    do {
        REQUIRE(device.receive(call, UDP_RPC_CALL, timeout));
        UdpRpc reply = call;
        reply.type = UDP_RPC_REPLY;
        reply.status = 0;
        device.send(reply);
    } while(call.method != method);
    Time time{};
    memcpy(&time, call.payload, sizeof(time));
    return time;
}

template <typename Args>
void callHost(FakeDevice& device, uint16_t method, const Args& args) {
    static uint32_t callId = 0;
    UdpRpc call{UDP_MAGIC, UDP_VERSION, UDP_RPC_CALL, TEST_TOKEN, ++callId, method, 0, {}};
    memcpy(call.payload, &args, sizeof(args));
    device.send(call);
}

bool countFromArrives(FakeDevice& device) {
    UdpRpc call{};
    while(device.receive(call, UDP_RPC_CALL, 100ms)) {
        if(call.method == COUNT_FROM) return true;
    }
    return false;
}

constexpr int64_t MS = 1000000;

// Two armed devices with 30 fps cameras
class SyncedDevices {
   public:
    SyncedDevices() {
        REQUIRE(first.bound);
        REQUIRE(second.bound);
        auto begin = std::async(std::launch::async, [this] { dai::SyncStartGroup::begin(this, {{&firstHost, 1}, {&secondHost, 2}}); });
        generation = confirmCall(first, ARM).generation;
        CHECK(confirmCall(second, ARM).generation == generation);
    }
    ~SyncedDevices() {
        dai::SyncStartGroup::end(this);
    }

    // Both report READY, returns the common start time
    int64_t start(int64_t firstLeadNs, int64_t secondLeadNs) {
        callHost(first, READY, Ready{generation, 1, 30000, 0, firstLeadNs});
        callHost(second, READY, Ready{generation, 2, 30000, 0, secondLeadNs});
        const int64_t startNs = confirmCall(first, START_AT).hostNs;
        CHECK(confirmCall(second, START_AT).hostNs == startNs);
        return startNs;
    }

    TimesyncUdpResponder firstHost{"127.0.0.1", TEST_TOKEN, &firstHost}, secondHost{"127.0.0.2", TEST_TOKEN, &secondHost};
    FakeDevice first, second{INADDR_LOOPBACK + 1};
    uint32_t generation = 0;
};

}  // namespace

TEST_CASE("UDP timesync answers a device and carries calls both ways", "[timesync]") {
    REQUIRE(TimesyncUdpResponder::supported());
    TimesyncUdpResponder host("127.0.0.1", TEST_TOKEN);
    REQUIRE(host.ok());
    // The device's port opens later, as when the firmware starts after the host: the HELLOs until then are refused
    std::this_thread::sleep_for(100ms);
    FakeDevice device;
    REQUIRE(device.bound);

    UdpMsg hello{};
    REQUIRE(device.receive(hello, UDP_HELLO, 3000ms));
    CHECK(hello.token == TEST_TOKEN);

    const UdpMsg req{UDP_MAGIC, UDP_VERSION, UDP_REQ, TEST_TOKEN, 42, 0, 0, 0, 0, 0};
    device.send(req);
    UdpMsg resp{}, fup{};
    REQUIRE(device.receive(resp, UDP_RESP, 1000ms));
    REQUIRE(device.receive(fup, UDP_FUP, 1000ms));
    CHECK(resp.seq == 42);
    CHECK(fup.seq == 42);
    CHECK(resp.t2 > 0);
    CHECK(fup.t2 == resp.t2);
    CHECK(fup.t3 >= fup.t2);
    for(int i = 0; i < 100 && host.answered() == 0; ++i) std::this_thread::sleep_for(10ms);
    CHECK(host.answered() == 1);

    std::promise<CallResult> done;
    TimesyncUdpResponder::RpcPayload args{};
    args[0] = 7;
    host.call(0x0102, args, 2000ms, [&](bool replied, uint16_t status, const TimesyncUdpResponder::RpcPayload& reply) {
        done.set_value({replied, status, reply[0]});
    });
    UdpRpc call{};
    REQUIRE(device.receive(call, UDP_RPC_CALL, 1000ms));
    CHECK(call.method == 0x0102);
    CHECK(call.payload[0] == 7);
    UdpRpc answer = call;
    answer.type = UDP_RPC_REPLY;
    answer.status = 5;
    answer.payload[0] = 8;
    device.send(answer);
    auto result = done.get_future();
    REQUIRE(result.wait_for(2s) == std::future_status::ready);
    const auto reply = result.get();
    CHECK(reply.replied);
    CHECK(reply.status == 5);
    CHECK(reply.first == 8);

    host.setRpcHandler([](uint16_t method, const TimesyncUdpResponder::RpcPayload& in, TimesyncUdpResponder::RpcPayload& out) -> uint16_t {
        out[0] = static_cast<uint8_t>(in[0] + 1);
        return method == 0x0203 ? 0 : TimesyncUdpResponder::RPC_UNKNOWN_METHOD;
    });
    UdpRpc request{UDP_MAGIC, UDP_VERSION, UDP_RPC_CALL, TEST_TOKEN, 1000, 0x0203, 0, {41}};
    device.send(request);
    UdpRpc response{};
    REQUIRE(device.receive(response, UDP_RPC_REPLY, 1000ms));
    CHECK(response.callId == 1000);
    CHECK(response.status == 0);
    CHECK(response.payload[0] == 42);
}

TEST_CASE("UDP timesync answers every request of the firmware's grid", "[timesync]") {
    // By default the host busy-polls its socket around each expected request (DEPTHAI_TIMESYNC_SPIN). The device skips one
    // request in the middle, so one window closes without it and the host has to find the grid again.
    TimesyncUdpResponder host("127.0.0.1", TEST_TOKEN);
    REQUIRE(host.ok());
    FakeDevice device;
    REQUIRE(device.bound);
    UdpMsg hello{};
    REQUIRE(device.receive(hello, UDP_HELLO, 3000ms));

    constexpr int requests = 60;
    constexpr auto period = 10ms;
    auto next = std::chrono::steady_clock::now();
    for(int i = 0; i < requests; ++i) {
        next += i == requests / 2 ? 3 * period : period;
        std::this_thread::sleep_until(next);
        const UdpMsg req{UDP_MAGIC, UDP_VERSION, UDP_REQ, TEST_TOKEN, static_cast<uint64_t>(100 + i), 0, 0, 0, 0, 0};
        const int64_t t1 = steadyNs();
        device.send(req);
        UdpMsg resp{}, fup{};
        REQUIRE(device.receive(resp, UDP_RESP, 1000ms));
        const int64_t t4 = steadyNs();
        REQUIRE(device.receive(fup, UDP_FUP, 1000ms));
        CHECK(resp.seq == req.seq);
        CHECK(fup.seq == req.seq);
        // One steady clock on both ends: the host's stamps lie between the device's send and its receive of the reply
        CHECK(fup.t2 >= t1);
        CHECK(fup.t3 >= fup.t2);
        CHECK(fup.t3 <= t4);
    }
    for(int i = 0; i < 100 && host.answered() < requests; ++i) std::this_thread::sleep_for(10ms);
    CHECK(host.answered() == requests);
}

#ifndef __APPLE__  // It has no second loopback address
TEST_CASE("Synchronized start: all devices count from the latest first frame", "[timesync]") {
    struct Case {
        double firstLaterMs, secondLaterMs;
        int expectedFrame;
    };
    // The error of the clocks does not move the count. A later first frame does: to a frame boundary from which no camera misses a frame
    const auto c = GENERATE(Case{0, 0, 0}, Case{0, 0.9, 0}, Case{0, 2, 2}, Case{0, 100, 5}, Case{70, 0, 4});
    CAPTURE(c.firstLaterMs, c.secondLaterMs);
    SyncedDevices devices;
    const int64_t readyNs = steadyNs();
    const int64_t startNs = devices.start(350 * MS, 250 * MS);
    CHECK(startNs >= readyNs + 350 * MS);

    const auto counting = [&](double laterMs) {
        const int64_t firstNs = startNs + static_cast<int64_t>(laterMs * MS);
        return Counting{devices.generation, firstNs, firstNs + 50 * MS, startNs + 1000 * MS};
    };
    callHost(
        devices.second, COUNTING, Counting{devices.generation - 1, startNs + 500 * MS, startNs + 550 * MS, startNs + 1000 * MS});  // of an earlier pipeline
    callHost(devices.first, COUNTING, counting(c.firstLaterMs));
    CHECK_FALSE(countFromArrives(devices.first));
    callHost(devices.second, COUNTING, counting(c.secondLaterMs));
    const auto from = confirmCall(devices.first, COUNT_FROM);
    CHECK(from.generation == devices.generation);
    CHECK(std::abs(from.hostNs - startNs - c.expectedFrame * 1000 * MS / 30) <= 1);
    CHECK(confirmCall(devices.second, COUNT_FROM).hostNs == from.hostNs);
}

TEST_CASE("Synchronized start: the count begins later when a device cannot hold its frames any longer", "[timesync]") {
    SyncedDevices devices;
    const int64_t startNs = devices.start(1 * MS, 1 * MS);
    std::this_thread::sleep_for(std::chrono::nanoseconds(startNs - steadyNs()));
    const int64_t nowNs = steadyNs();
    callHost(devices.first, COUNTING, Counting{devices.generation, startNs, startNs + 50 * MS, nowNs});
    callHost(devices.second, COUNTING, Counting{devices.generation, startNs, startNs + 50 * MS, nowNs + 1000 * MS});
    CHECK(confirmCall(devices.first, COUNT_FROM).hostNs >= nowNs + 100 * MS);
}

TEST_CASE("Synchronized start: the others count without a device that sends no frames", "[timesync]") {
    SyncedDevices devices;
    const int64_t startNs = devices.start(1 * MS, 1 * MS);
    callHost(devices.first, COUNTING, Counting{devices.generation, startNs, startNs + 50 * MS, startNs + 10000 * MS});
    CHECK(confirmCall(devices.first, COUNT_FROM, 6000ms).hostNs == startNs);
}

TEST_CASE("Synchronized start: RVC2 firmware reports no lead time and does not count", "[timesync]") {
    SyncedDevices devices;
    const int64_t readyNs = steadyNs();
    const bool onlyRvc2 = GENERATE(false, true);
    const int64_t startNs = devices.start(onlyRvc2 ? 0 : 1 * MS, 0);
    CHECK(startNs >= readyNs + 150 * MS);
    if(!onlyRvc2) {
        callHost(devices.first, COUNTING, Counting{devices.generation, startNs + 70 * MS, startNs + 100 * MS, startNs + 1000 * MS});
        CHECK(confirmCall(devices.first, COUNT_FROM).hostNs == startNs + 100 * MS);
    }
    CHECK_FALSE(countFromArrives(devices.second));
}

TEST_CASE("Automatic PTP needs devices that hear each other", "[timesync]") {
    const bool automatic = GENERATE(true, false);
    const bool connected = GENERATE(true, false);
    CAPTURE(automatic, connected);
    TimesyncUdpResponder firstHost("127.0.0.1", TEST_TOKEN, &firstHost), secondHost("127.0.0.2", TEST_TOKEN, &secondHost);
    std::atomic<bool> stop{false};
    // Answers the host like the firmware does, returns the roles that it got
    const auto serve = [&](uint32_t address, bool hearsMaster) {
        FakeDevice device(address);
        std::vector<uint8_t> roles;
        uint32_t lastCall = 0;
        while(!stop) {
            UdpRpc call{};
            if(!device.receive(call, UDP_RPC_CALL, 20ms)) continue;
            if(call.method == PTP_START && call.callId != lastCall) roles.push_back(call.payload[0]);
            lastCall = call.callId;
            PtpInfo info{};
            info.offsetNs = hearsMaster ? 500 : -1;
            call.type = UDP_RPC_REPLY;
            call.status = 0;
            memcpy(call.payload, &info, sizeof(info));
            device.send(call);
        }
        return roles;
    };
    auto first = std::async(std::launch::async, serve, INADDR_LOOPBACK, false);
    auto second = std::async(std::launch::async, serve, INADDR_LOOPBACK + 1, connected);
    const auto setup = dai::PtpGroup::setUp({&firstHost, &secondHost}, automatic);
    stop = true;
    const bool runs = connected || !automatic;
    CHECK(setup.ok == runs);
    CHECK(setup.slaves == (runs ? std::vector<const void*>{&secondHost} : std::vector<const void*>{}));
    CHECK(first.get() == (runs ? std::vector<uint8_t>{PTP_MASTER} : std::vector<uint8_t>{PTP_MASTER, PTP_NONE}));
    CHECK(second.get() == (runs ? std::vector<uint8_t>{PTP_SLAVE} : std::vector<uint8_t>{PTP_SLAVE, PTP_NONE}));
}

TEST_CASE("Synchronized start does not wait long for devices whose UDP port is blocked", "[timesync]") {
    TimesyncUdpResponder firstHost("127.0.0.1", TEST_TOKEN, &firstHost), secondHost("127.0.0.2", TEST_TOKEN, &secondHost);
    const int64_t beginNs = steadyNs();
    dai::SyncStartGroup::begin(&firstHost, {{&firstHost, 1}, {&secondHost, 1}});
    CHECK(steadyNs() - beginNs < 3000 * MS);
    dai::SyncStartGroup::end(&firstHost);
}
#endif
