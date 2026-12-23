#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <future>
#include <thread>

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
    FakeDevice() {
#ifdef _WIN32
        WSADATA data;
        WSAStartup(MAKEWORD(2, 2), &data);
#endif
        fd = socket(AF_INET, SOCK_DGRAM, 0);
        struct sockaddr_in a = {};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(TimesyncUdpResponder::DEVICE_PORT));
        a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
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
