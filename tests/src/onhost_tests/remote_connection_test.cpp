#include <catch2/catch_test_macros.hpp>

#include "depthai/pipeline/MessageQueue.hpp"
#include "depthai/remote_connection/RemoteConnection.hpp"
#define CATCH_CONFIG_MAIN
#include <catch2/catch_all.hpp>

#include "depthai/depthai.hpp"

#ifndef _WIN32
    #include <netinet/in.h>
    #include <sys/socket.h>
    #include <unistd.h>

    #include <array>
    #include <memory>
    #include <vector>
#endif

TEST_CASE("Basic remote connection test") {
    dai::RemoteConnection remoteConnection;
    auto inputQueue = remoteConnection.addTopic("input", "group");
}

TEST_CASE("Basic remote connection test with topic removal") {
    dai::RemoteConnection remoteConnection;
    for(int i = 0; i < 10; i++) {
        auto imgFrame = std::make_shared<dai::ImgFrame>();
        auto inputQueue = remoteConnection.addTopic("input", "group");
        inputQueue->send(imgFrame);
        remoteConnection.removeTopic("input");
        REQUIRE_THROWS_AS(inputQueue->send(imgFrame), dai::MessageQueue::QueueException);
    }
}

#ifndef _WIN32
static sockaddr_in makeAddress(uint32_t host, uint16_t port) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(host);
    address.sin_port = htons(port);
    return address;
}

class Socket {
   public:
    Socket() : fd(::socket(AF_INET, SOCK_STREAM, 0)) {
        REQUIRE(fd >= 0);
    }
    explicit Socket(int descriptor) : fd(descriptor) {
        REQUIRE(fd >= 0);
    }
    ~Socket() {
        ::close(fd);
    }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;

    bool bindTo(uint16_t port) {
        auto address = makeAddress(INADDR_ANY, port);
        return ::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0;
    }

    uint16_t localPort() const {
        sockaddr_in address{};
        socklen_t length = sizeof(address);
        REQUIRE(::getsockname(fd, reinterpret_cast<sockaddr*>(&address), &length) == 0);
        return ntohs(address.sin_port);
    }

    int fd;
};

class Listener : public Socket {
   public:
    explicit Listener(uint16_t port = 0) {
        int one = 1;
        REQUIRE(::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) == 0);
        REQUIRE(bindTo(port));
        REQUIRE(::listen(fd, 1) == 0);
    }
};

static std::vector<uint16_t> freePorts(size_t count) {
    std::vector<std::unique_ptr<Listener>> listeners;
    std::vector<uint16_t> ports;
    for(size_t i = 0; i < count; ++i) {
        listeners.push_back(std::make_unique<Listener>());
        ports.push_back(listeners.back()->localPort());
    }
    return ports;
}

static uint16_t portWithServerSideTimeWait() {
    Listener listener;
    const auto port = listener.localPort();
    Socket client;
    auto address = makeAddress(INADDR_LOOPBACK, port);
    REQUIRE(::connect(client.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    { Socket accepted(::accept(listener.fd, nullptr, nullptr)); }
    char byte = 0;
    REQUIRE(::recv(client.fd, &byte, 1, 0) == 0);
    return port;
}

TEST_CASE("RemoteConnection binds an http port that has server-side connections in TIME_WAIT") {
    const auto httpPort = portWithServerSideTimeWait();
    REQUIRE_FALSE(Socket().bindTo(httpPort));
    REQUIRE_NOTHROW(dai::RemoteConnection(dai::RemoteConnection::DEFAULT_ADDRESS, freePorts(1)[0], true, httpPort));
}

TEST_CASE("RemoteConnection throws a catchable error when a live listener holds one of its ports") {
    const auto ports = freePorts(3);
    const auto webSocketPort = ports[0];
    const auto httpPort = ports[1];

    SECTION("plain socket listener on the http port") {
        Listener listener(httpPort);
        REQUIRE_THROWS_WITH(dai::RemoteConnection(dai::RemoteConnection::DEFAULT_ADDRESS, webSocketPort, true, httpPort),
                            Catch::Matchers::ContainsSubstring("http server"));
    }

    SECTION("another RemoteConnection on the http port") {
        dai::RemoteConnection first(dai::RemoteConnection::DEFAULT_ADDRESS, ports[2], true, httpPort);
        REQUIRE_THROWS_WITH(dai::RemoteConnection(dai::RemoteConnection::DEFAULT_ADDRESS, webSocketPort, true, httpPort),
                            Catch::Matchers::ContainsSubstring("http server"));
    }

    SECTION("plain socket listener on the websocket port") {
        Listener listener(webSocketPort);
        REQUIRE_THROWS_WITH(dai::RemoteConnection(dai::RemoteConnection::DEFAULT_ADDRESS, webSocketPort, true, httpPort),
                            Catch::Matchers::ContainsSubstring("websocket server"));
    }

    REQUIRE_NOTHROW(dai::RemoteConnection(dai::RemoteConnection::DEFAULT_ADDRESS, webSocketPort, true, httpPort));
}

static std::string httpGet(uint16_t port, const std::string& path) {
    Socket client;
    auto address = makeAddress(INADDR_LOOPBACK, port);
    REQUIRE(::connect(client.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    const std::string request = "GET " + path + " HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n";
    REQUIRE(::send(client.fd, request.data(), request.size(), 0) == static_cast<ssize_t>(request.size()));
    std::string response;
    std::array<char, 4096> buf{};
    ssize_t n = 0;
    while((n = ::recv(client.fd, buf.data(), buf.size(), 0)) > 0) {
        response.append(buf.data(), static_cast<size_t>(n));
    }
    return response;
}

TEST_CASE("RemoteConnection HTTP server serves GET requests and shuts down cleanly") {
    const auto ports = freePorts(2);
    const auto webSocketPort = ports[0];
    const auto httpPort = ports[1];
    {
        dai::RemoteConnection remote("127.0.0.1", webSocketPort, true, httpPort);
        const auto rootResp = httpGet(httpPort, "/");
        CHECK(rootResp.rfind("HTTP/1.1 200", 0) == 0);
        const auto missingResp = httpGet(httpPort, "/__nonexistent_test_path__");
        CHECK(missingResp.rfind("HTTP/1.1 404", 0) == 0);
        CHECK(missingResp.find("File not found") != std::string::npos);
    }
    REQUIRE_NOTHROW(Listener(httpPort));
}
#endif
