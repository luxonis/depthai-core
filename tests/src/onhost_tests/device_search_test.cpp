#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

#include <atomic>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "depthai/device/DeviceBase.hpp"

namespace {

constexpr std::uint32_t LOOPBACK_BROADCAST = 0x7FFFFFFF;  // 127.255.255.255
constexpr std::uint32_t FIRST_CAMERA = 0x7F4D0001;        // 127.77.0.1
constexpr std::uint16_t DISCOVERY_PORT = 11491;

int udpSocket(std::uint32_t ip, std::uint16_t port) {
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    const int on = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(port);
    address.sin_addr.s_addr = htonl(ip);
    REQUIRE(bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    return fd;
}

// Network cameras on this computer. A host sends two search packets into a network, and a camera answers each of them.
class FakeCameras {
   public:
    explicit FakeCameras(int count) : listener(udpSocket(LOOPBACK_BROADCAST, DISCOVERY_PORT)) {
        const timeval pollPeriod{0, 100000};
        setsockopt(listener, SOL_SOCKET, SO_RCVTIMEO, &pollPeriod, sizeof(pollPeriod));
        for(int i = 0; i < count; ++i) sockets.push_back(udpSocket(FIRST_CAMERA + i, 0));
        thread = std::thread([this] { answerSearches(); });
    }

    ~FakeCameras() {
        stop = true;
        thread.join();
        close(listener);
        for(int fd : sockets) close(fd);
    }

    static std::string id(std::size_t camera) {
        return "FAKECAMERA" + std::to_string(camera);
    }

   private:
    struct Answer {
        std::uint32_t command = 4;  // TCPIP_HOST_CMD_DEVICE_DISCOVERY_EX of XLink
        char id[32] = {};
        std::uint32_t state = 1;     // TCPIP_HOST_STATE_BOOTED
        std::uint32_t protocol = 4;  // TCPIP_HOST_PROTOCOL_TCP_IP
        std::uint32_t platform = 3;  // TCPIP_HOST_PLATFORM_RVC3: programs that look for an RVC2 or RVC4 camera at the same time skip it
        std::uint16_t ports[2] = {};
    };

    void answerSearches() {
        while(!stop) {
            std::uint32_t command = 0;
            sockaddr_in host{};
            socklen_t length = sizeof(host);
            if(recvfrom(listener, &command, sizeof(command), 0, reinterpret_cast<sockaddr*>(&host), &length) != sizeof(command)) continue;
            for(std::size_t i = 0; i < sockets.size(); ++i) {
                Answer answer;
                std::snprintf(answer.id, sizeof(answer.id), "%s", id(i).c_str());
                for(int packet = 0; packet < 2; ++packet) sendto(sockets[i], &answer, sizeof(answer), 0, reinterpret_cast<sockaddr*>(&host), length);
            }
        }
    }

    int listener;
    std::vector<int> sockets;
    std::atomic<bool> stop{false};
    std::thread thread;
};

}  // namespace

TEST_CASE("A device search finds each network camera when more than 64 answers come") {
    setenv("DEPTHAI_PROTOCOL", "tcpip", 1);
    for(const auto* filter : {"DEPTHAI_PLATFORM", "DEPTHAI_DEVICE_NAME_LIST", "DEPTHAI_DEVICE_ID_LIST", "DEPTHAI_DEVICE_MXID_LIST"}) unsetenv(filter);
    constexpr int CAMERAS = 40;
    const FakeCameras cameras(CAMERAS);
    std::set<std::string> found;
    for(const auto& info : dai::DeviceBase::getAllConnectedDevices()) found.insert(info.getDeviceId());
    for(int i = 0; i < CAMERAS; ++i) {
        CAPTURE(i);
        CHECK(found.count(FakeCameras::id(i)) == 1);
    }
}
