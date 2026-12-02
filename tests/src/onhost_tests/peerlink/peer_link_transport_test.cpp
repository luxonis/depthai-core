// Peer-link transport (direct device-to-device links) over XLink on the loopback interface: the producer listener and
// streams, the consumer client and the reconnecting receiver that the device firmware runs, in one process. Raw
// POSIX sockets play peers that do not speak XLink.

#include <XLink/XLink.h>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <numeric>
#include <string>
#include <thread>
#include <vector>

#include "depthai/pipeline/datatype/Buffer.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/pipeline/datatype/MessageGroup.hpp"
#include "depthai/pipeline/datatype/NNData.hpp"
#include "peerlink/PeerLinkClient.hpp"
#include "peerlink/PeerLinkListener.hpp"
#include "peerlink/PeerLinkProtocol.hpp"
#include "peerlink/PeerLinkXLink.hpp"

using namespace std::chrono_literals;
using dai::peerlink::ConnectStatus;
using dai::peerlink::PeerLinkClient;
using dai::peerlink::PeerLinkListener;
using dai::peerlink::PeerLinkReceiver;
using dai::peerlink::Token;

namespace {

constexpr const char* LISTENER_ID = "producer-device";

Token makeToken(std::uint8_t seed) {
    Token token{};
    for(std::size_t i = 0; i < token.size(); i++) token[i] = static_cast<std::uint8_t>(seed + i);
    return token;
}

// A port that nothing listens on right now (bound and released; the test binds it again right away)
std::uint16_t freePort() {
    const int sock = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    ::bind(sock, reinterpret_cast<sockaddr*>(&addr), sizeof(addr));
    socklen_t length = sizeof(addr);
    ::getsockname(sock, reinterpret_cast<sockaddr*>(&addr), &length);
    ::close(sock);
    return ntohs(addr.sin_port);
}

PeerLinkListener::Config listenerConfig(std::uint16_t port = 0) {
    PeerLinkListener::Config config;
    config.bindAddress = "127.0.0.1";
    config.port = port != 0 ? port : freePort();
    config.listenerId = LISTENER_ID;
    config.handshakeTimeout = 500ms;
    config.keepAliveTimeout = 2000ms;
    return config;
}

PeerLinkClient::Config clientConfig(std::uint16_t port, const std::string& stream, const Token& token) {
    PeerLinkClient::Config config;
    config.endpoints = {dai::peerlink::formatEndpoint("127.0.0.1", port)};
    config.streamName = stream;
    config.token = token;
    config.consumerId = "consumer-device";
    config.connectTimeout = 500ms;
    config.keepAliveTimeout = 2000ms;
    return config;
}

// The listener accepts on its own thread and between two connections its port is closed for a moment: a consumer
// retries a refused connection, as PeerLinkReceiver does
ConnectStatus connectRetrying(PeerLinkClient& client, std::string* detail = nullptr, std::chrono::milliseconds timeout = 3000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(true) {
        const auto status = client.connect(detail);
        if(status != ConnectStatus::UNREACHABLE || std::chrono::steady_clock::now() > deadline) return status;
        std::this_thread::sleep_for(20ms);
    }
}

std::optional<std::string> probeRetrying(std::uint16_t port, std::chrono::milliseconds probeTimeout = 500ms) {
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while(true) {
        auto listenerId = dai::peerlink::probe("127.0.0.1", port, probeTimeout);
        if(listenerId || std::chrono::steady_clock::now() > deadline) return listenerId;
        std::this_thread::sleep_for(20ms);
    }
}

std::shared_ptr<dai::Buffer> makeBuffer(std::size_t size, std::int64_t sequenceNum) {
    auto buffer = std::make_shared<dai::Buffer>();
    std::vector<std::uint8_t> data(size);
    for(std::size_t i = 0; i < size; i++) data[i] = static_cast<std::uint8_t>(((i * 31) + sequenceNum) & 0xFF);
    buffer->setData(std::move(data));
    buffer->setSequenceNum(sequenceNum);
    return buffer;
}

bool sameBytes(dai::span<const std::uint8_t> a, dai::span<const std::uint8_t> b) {
    return a.size() == b.size() && std::equal(a.begin(), a.end(), b.begin());
}

bool waitFor(const std::function<bool()>& condition, std::chrono::milliseconds timeout = 2000ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(std::chrono::steady_clock::now() < deadline) {
        if(condition()) return true;
        std::this_thread::sleep_for(5ms);
    }
    return condition();
}

// Waits until the stream has a consumer (the reply goes out before the producer attaches the consumer)
bool waitForConsumer(const std::shared_ptr<dai::peerlink::PeerLinkStream>& stream, std::chrono::milliseconds timeout = 2000ms) {
    return waitFor([&]() { return stream->hasConsumer(); }, timeout);
}

// An XLink server that is not a PeerLinkListener: accepts clients on `port` and hands each link to `serve`, which
// owns it, until stopped
class FakeProducer {
   public:
    FakeProducer(std::uint16_t port, std::function<void(const dai::peerlink::LinkHandle&)> serve) : port(port), serve(std::move(serve)) {
        dai::peerlink::initializeXLink();
        thread = std::thread([this]() { run(); });
    }
    ~FakeProducer() {
        running = false;
        // Wakes the accept with a connection of its own
        while(!finished) {
            std::string path = dai::peerlink::formatEndpoint("127.0.0.1", this->port);
            XLinkHandler_t handler{};
            handler.devicePath = path.data();
            handler.protocol = X_LINK_TCP_IP;
            if(XLinkConnectWithTimeout(&handler, 500) == X_LINK_SUCCESS) {
                dai::peerlink::closeLink(dai::peerlink::linkOpened(static_cast<linkId_t>(handler.linkId)));
            }
            std::this_thread::sleep_for(20ms);
        }
        thread.join();
    }
    FakeProducer(const FakeProducer&) = delete;
    FakeProducer& operator=(const FakeProducer&) = delete;
    FakeProducer(FakeProducer&&) = delete;
    FakeProducer& operator=(FakeProducer&&) = delete;

    std::atomic<int> accepted{0};

   private:
    void run() {
        while(running) {
            std::string path = dai::peerlink::formatEndpoint("127.0.0.1", port);
            XLinkHandler_t handler{};
            handler.devicePath = path.data();
            handler.protocol = X_LINK_TCP_IP;
            if(XLinkServerOnlyWithTimeout(&handler, 500) != X_LINK_SUCCESS) continue;
            const auto link = dai::peerlink::linkOpened(static_cast<linkId_t>(handler.linkId));
            if(!running) {
                dai::peerlink::closeLink(link);
                break;
            }
            accepted++;
            serve(link);
        }
        finished = true;
    }

    const std::uint16_t port;
    const std::function<void(const dai::peerlink::LinkHandle&)> serve;
    std::atomic<bool> running{true};
    std::atomic<bool> finished{false};
    std::thread thread;
};

// Reads the consumer's Hello on a new link and answers it; returns the control stream, INVALID_STREAM_ID on failure
streamId_t answerHello(const dai::peerlink::LinkHandle& link, const dai::peerlink::Reply& reply) {
    XLinkSetKeepAlive(link.id, 2000);
    const auto control = XLinkOpenStream(link.id, dai::peerlink::PEERLINK_CONTROL_STREAM, 4096);
    nlohmann::json hello;
    if(control == INVALID_STREAM_ID || dai::peerlink::readControl(control, 1000ms, hello) != dai::peerlink::ReadStatus::OK) return INVALID_STREAM_ID;
    return dai::peerlink::writeControl(control, dai::peerlink::toJson(reply)) ? control : INVALID_STREAM_ID;
}

}  // namespace

TEST_CASE("Peer-link control messages round trip") {
    dai::peerlink::Hello hello;
    hello.probe = true;
    hello.token = makeToken(7);
    hello.streamName = "__p_12";
    hello.consumerId = "consumer";
    const auto parsedHello = dai::peerlink::helloFromJson(dai::peerlink::toJson(hello));
    REQUIRE(parsedHello.version == dai::peerlink::PEERLINK_PROTOCOL_VERSION);
    REQUIRE(parsedHello.probe);
    REQUIRE(parsedHello.token == hello.token);
    REQUIRE(parsedHello.streamName == hello.streamName);
    REQUIRE(parsedHello.consumerId == hello.consumerId);

    dai::peerlink::Reply reply;
    reply.status = dai::peerlink::ReplyStatus::BAD_TOKEN;
    reply.listenerId = "abc";
    const auto parsedReply = dai::peerlink::replyFromJson(dai::peerlink::toJson(reply));
    REQUIRE(parsedReply.status == dai::peerlink::ReplyStatus::BAD_TOKEN);
    REQUIRE(parsedReply.version == dai::peerlink::PEERLINK_PROTOCOL_VERSION);
    REQUIRE(parsedReply.listenerId == "abc");

    REQUIRE(dai::peerlink::tokenFromHex(dai::peerlink::tokenToHex(hello.token)) == hello.token);
    REQUIRE_THROWS_AS(dai::peerlink::tokenFromHex("00ff"), std::runtime_error);
    REQUIRE_THROWS_AS(dai::peerlink::tokenFromHex(std::string(32, 'x')), std::runtime_error);
    REQUIRE_THROWS_AS(dai::peerlink::helloFromJson(nlohmann::json{{"version", dai::peerlink::PEERLINK_PROTOCOL_VERSION}}), std::runtime_error);
    REQUIRE_THROWS_AS(dai::peerlink::replyFromJson(nlohmann::json{{"status", 9}, {"version", 2}, {"listenerId", ""}}), std::runtime_error);
    // A Hello of another version is read for its version only, so the producer can answer BAD_VERSION
    const auto otherVersion = dai::peerlink::helloFromJson(nlohmann::json{{"version", 99}});
    REQUIRE(otherVersion.version == 99);
}

TEST_CASE("Peer-link handshake connects a consumer to a registered stream") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));

    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    std::string detail;
    REQUIRE(connectRetrying(client, &detail) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    auto sent = makeBuffer(1000, 42);
    REQUIRE(stream->send(sent));
    auto received = std::dynamic_pointer_cast<dai::Buffer>(client.receive());
    REQUIRE(received != nullptr);
    REQUIRE(received->getSequenceNum() == 42);
    REQUIRE(sameBytes(received->getData(), sent->getData()));
    REQUIRE(stream->getStats().sent == 1);
    REQUIRE(stream->getStats().connections == 1);
}

TEST_CASE("Peer-link rejects a consumer with another pipeline's token") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));

    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(99)));
    std::string detail;
    REQUIRE(connectRetrying(client, &detail) == ConnectStatus::BAD_TOKEN);
    REQUIRE_FALSE(client.isConnected());
    std::this_thread::sleep_for(100ms);
    REQUIRE_FALSE(stream->hasConsumer());
}

TEST_CASE("Peer-link rejects another protocol version") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    listener.registerStream("__p_1", makeToken(1));
    REQUIRE(probeRetrying(listener.getPort()).has_value());

    std::string path = dai::peerlink::formatEndpoint("127.0.0.1", listener.getPort());
    XLinkHandler_t handler{};
    handler.devicePath = path.data();
    handler.protocol = X_LINK_TCP_IP;
    REQUIRE(XLinkConnectWithTimeout(&handler, 1000) == X_LINK_SUCCESS);
    const auto link = dai::peerlink::linkOpened(static_cast<linkId_t>(handler.linkId));
    const auto control = XLinkOpenStream(link.id, dai::peerlink::PEERLINK_CONTROL_STREAM, 4096);
    REQUIRE(control != INVALID_STREAM_ID);
    REQUIRE(dai::peerlink::writeControl(control, nlohmann::json{{"version", dai::peerlink::PEERLINK_PROTOCOL_VERSION + 1}}));
    nlohmann::json replyJson;
    REQUIRE(dai::peerlink::readControl(control, 1000ms, replyJson) == dai::peerlink::ReadStatus::OK);
    const auto reply = dai::peerlink::replyFromJson(replyJson);
    REQUIRE(reply.status == dai::peerlink::ReplyStatus::BAD_VERSION);
    REQUIRE(reply.version == dai::peerlink::PEERLINK_PROTOCOL_VERSION);
    dai::peerlink::closeLink(link);
}

TEST_CASE("Peer-link listener closes a client that does not speak XLink and keeps serving") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    REQUIRE(probeRetrying(listener.getPort()).has_value());

    // Connects over TCP and stays silent: the listener gives up on it after the handshake timeout (500 ms)
    const int silent = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(listener.getPort());
    bool silentConnected = false;
    for(int attempt = 0; attempt < 100 && !silentConnected; attempt++) {
        silentConnected = ::connect(silent, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
        if(!silentConnected) std::this_thread::sleep_for(10ms);
    }
    REQUIRE(silentConnected);

    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    const auto start = std::chrono::steady_clock::now();
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(std::chrono::steady_clock::now() - start < 2s);
    REQUIRE(waitForConsumer(stream));
    REQUIRE(stream->send(makeBuffer(10, 1)));
    REQUIRE(client.receive() != nullptr);
    ::close(silent);
}

TEST_CASE("Peer-link listener serves probes while a consumer stays silent in the handshake") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    REQUIRE(probeRetrying(listener.getPort()).has_value());
    // Connects over XLink and never sends a Hello: its handshake waits 500 ms on its own thread
    std::string path = dai::peerlink::formatEndpoint("127.0.0.1", listener.getPort());
    XLinkHandler_t handler{};
    handler.devicePath = path.data();
    handler.protocol = X_LINK_TCP_IP;
    REQUIRE(XLinkConnectWithTimeout(&handler, 1000) == X_LINK_SUCCESS);
    const auto link = dai::peerlink::linkOpened(static_cast<linkId_t>(handler.linkId));

    const auto start = std::chrono::steady_clock::now();
    REQUIRE(probeRetrying(listener.getPort(), 300ms).has_value());
    REQUIRE(std::chrono::steady_clock::now() - start < 450ms);
    dai::peerlink::closeLink(link);
}

TEST_CASE("Peer-link probe returns the listener id") {
    auto config = listenerConfig();
    PeerLinkListener listener(config);
    listener.start();
    const auto listenerId = probeRetrying(listener.getPort());
    REQUIRE(listenerId.has_value());
    REQUIRE(*listenerId == LISTENER_ID);

    listener.stop();
    REQUIRE_FALSE(dai::peerlink::probe("127.0.0.1", config.port, 300ms).has_value());
}

TEST_CASE("Peer-link probe retries within its time limit while the listener's port is closed") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    REQUIRE(probeRetrying(listener.getPort()).has_value());

    // A client that connects and never pings: the listener waits 500 ms for its ping, and its port is closed meanwhile
    const int silent = ::socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(listener.getPort());
    bool silentConnected = false;
    for(int attempt = 0; attempt < 100 && !silentConnected; attempt++) {
        silentConnected = ::connect(silent, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0;
        if(!silentConnected) std::this_thread::sleep_for(10ms);
    }
    REQUIRE(silentConnected);
    std::this_thread::sleep_for(50ms);

    // One probe, as the host plans a link: it tries again until the listener accepts
    const auto listenerId = dai::peerlink::probe("127.0.0.1", listener.getPort(), 1500ms);
    REQUIRE(listenerId.has_value());
    REQUIRE(*listenerId == LISTENER_ID);
    ::close(silent);
}

TEST_CASE("Peer-link probe gives up within its timeout") {
    // An address that routes nowhere (TEST-NET-1): the probe must not take longer than its timeout
    const auto start = std::chrono::steady_clock::now();
    REQUIRE_FALSE(dai::peerlink::probe("192.0.2.1", dai::peerlink::PEERLINK_DEFAULT_PORT, 300ms).has_value());
    REQUIRE(std::chrono::steady_clock::now() - start < 600ms);
    // A name is never looked up (a lookup has no time limit)
    REQUIRE_FALSE(dai::peerlink::probe("localhost", dai::peerlink::PEERLINK_DEFAULT_PORT, 300ms).has_value());
}

TEST_CASE("Peer-link consumer retries an unknown stream until the producer registers it") {
    PeerLinkListener listener(listenerConfig());
    listener.start();

    PeerLinkClient probeClient(clientConfig(listener.getPort(), "__p_late", makeToken(3)));
    REQUIRE(connectRetrying(probeClient) == ConnectStatus::UNKNOWN_STREAM);

    PeerLinkReceiver::Config config;
    config.client = clientConfig(listener.getPort(), "__p_late", makeToken(3));
    config.minRetryInterval = 20ms;
    config.maxRetryInterval = 100ms;
    PeerLinkReceiver receiver(config);
    std::shared_ptr<dai::ADatatype> received;
    std::thread consumer([&]() { received = receiver.receive(); });

    std::this_thread::sleep_for(300ms);
    REQUIRE_FALSE(receiver.isConnected());
    auto stream = listener.registerStream("__p_late", makeToken(3));
    REQUIRE(waitForConsumer(stream));
    REQUIRE(stream->send(makeBuffer(10, 1)));
    consumer.join();
    REQUIRE(received != nullptr);
    REQUIRE(receiver.getConnectionCount() == 1);
}

TEST_CASE("Peer-link carries a large ImgFrame and NNData byte exact") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    // 4032x3056 NV12 is about 18.5 MB; 20 MB of data also grows the stream beyond its first 5 MiB
    constexpr std::size_t FRAME_SIZE = 20 * 1024 * 1024;
    auto frame = std::make_shared<dai::ImgFrame>();
    std::vector<std::uint8_t> pixels(FRAME_SIZE);
    std::iota(pixels.begin(), pixels.end(), static_cast<std::uint8_t>(0));
    frame->setData(pixels);
    frame->setWidth(4096);
    frame->setHeight(3413);
    frame->setType(dai::ImgFrame::Type::NV12);
    frame->setSequenceNum(7);
    frame->setTimestamp(std::chrono::steady_clock::now());

    auto nnData = std::make_shared<dai::NNData>();
#ifdef DEPTHAI_XTENSOR_SUPPORT
    std::vector<float> values(1000);
    std::iota(values.begin(), values.end(), 0.5f);
    nnData->addTensor<float>("scores", values, dai::TensorInfo::DataType::FP32);
#endif
    nnData->setSequenceNum(8);

    std::atomic<bool> sentBoth{false};
    std::thread sender([&]() { sentBoth = stream->send(frame) && stream->send(nnData); });
    auto receivedFrame = std::dynamic_pointer_cast<dai::ImgFrame>(client.receive());
    auto receivedNNData = std::dynamic_pointer_cast<dai::NNData>(client.receive());
    sender.join();
    REQUIRE(sentBoth);

    REQUIRE(receivedFrame != nullptr);
    REQUIRE(receivedFrame->getWidth() == 4096);
    REQUIRE(receivedFrame->getHeight() == 3413);
    REQUIRE(receivedFrame->getType() == dai::ImgFrame::Type::NV12);
    REQUIRE(receivedFrame->getSequenceNum() == 7);
    REQUIRE(receivedFrame->getTimestamp() == frame->getTimestamp());
    REQUIRE(sameBytes(receivedFrame->getData(), frame->getData()));

    REQUIRE(receivedNNData != nullptr);
    REQUIRE(receivedNNData->getSequenceNum() == 8);
    REQUIRE(receivedNNData->getAllLayerNames() == nnData->getAllLayerNames());
    REQUIRE(sameBytes(receivedNNData->getData(), nnData->getData()));
}

TEST_CASE("Peer-link carries a MessageGroup with its parts") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    auto group = std::make_shared<dai::MessageGroup>();
    group->add("a", makeBuffer(100, 1));
    group->add("b", makeBuffer(0, 2));
    group->add("c", makeBuffer(5000, 3));
    group->setSequenceNum(9);
    REQUIRE(stream->send(group));
    // A message after the group must not be mistaken for a part
    REQUIRE(stream->send(makeBuffer(10, 4)));

    auto received = std::dynamic_pointer_cast<dai::MessageGroup>(client.receive());
    REQUIRE(received != nullptr);
    REQUIRE(received->getSequenceNum() == 9);
    REQUIRE(received->getNumMessages() == 3);
    for(const auto& name : {"a", "b", "c"}) {
        auto part = received->get<dai::Buffer>(name);
        REQUIRE(part != nullptr);
        REQUIRE(sameBytes(part->getData(), group->get<dai::Buffer>(name)->getData()));
        REQUIRE(part->getSequenceNum() == group->get<dai::Buffer>(name)->getSequenceNum());
    }
    auto next = std::dynamic_pointer_cast<dai::Buffer>(client.receive());
    REQUIRE(next != nullptr);
    REQUIRE(next->getSequenceNum() == 4);
}

TEST_CASE("Peer-link producer drops messages without a consumer and never waits for one") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));

    const auto start = std::chrono::steady_clock::now();
    for(int i = 0; i < 100; i++) {
        REQUIRE_FALSE(stream->send(makeBuffer(100000, i)));
    }
    REQUIRE(std::chrono::steady_clock::now() - start < 1s);
    REQUIRE(stream->getStats().dropped == 100);
    REQUIRE(stream->getStats().sent == 0);
}

TEST_CASE("Peer-link idle link stays connected") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    std::thread sender([&]() {
        // Idle for longer than the keepalive timeout (2 s): keepalive probes are answered, the link stays
        std::this_thread::sleep_for(3000ms);
        stream->send(makeBuffer(10, 5));
    });
    auto received = client.receive();
    sender.join();
    REQUIRE(received != nullptr);
    REQUIRE(stream->getStats().connections == 1);
}

TEST_CASE("Peer-link consumer returns when the producer goes away") {
    auto listener = std::make_unique<PeerLinkListener>(listenerConfig());
    listener->start();
    auto stream = listener->registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener->getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    std::thread stopper([&]() {
        std::this_thread::sleep_for(300ms);
        listener.reset();
    });
    const auto start = std::chrono::steady_clock::now();
    REQUIRE(client.receive() == nullptr);
    stopper.join();
    REQUIRE(std::chrono::steady_clock::now() - start < 2s);
    REQUIRE_FALSE(client.isConnected());
}

TEST_CASE("Peer-link newest consumer replaces the previous one") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));

    PeerLinkClient first(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(first) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));
    PeerLinkClient second(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(second) == ConnectStatus::CONNECTED);
    // The second consumer is attached once the stream counted it
    REQUIRE(waitFor([&]() { return stream->getStats().connections == 2; }));

    REQUIRE(stream->send(makeBuffer(10, 1)));
    auto received = second.receive();
    REQUIRE(received != nullptr);
    REQUIRE(first.receive() == nullptr);
}

TEST_CASE("Peer-link receiver reconnects after the producer restarts") {
    auto config = listenerConfig();
    auto listener = std::make_unique<PeerLinkListener>(config);
    listener->start();
    auto stream = listener->registerStream("__p_1", makeToken(1));

    PeerLinkReceiver::Config receiverConfig;
    receiverConfig.client = clientConfig(config.port, "__p_1", makeToken(1));
    receiverConfig.minRetryInterval = 20ms;
    receiverConfig.maxRetryInterval = 100ms;
    PeerLinkReceiver receiver(receiverConfig);

    std::atomic<int> receivedCount{0};
    std::thread consumer([&]() {
        while(receiver.receive() != nullptr) receivedCount++;
    });

    REQUIRE(waitForConsumer(stream));
    REQUIRE(stream->send(makeBuffer(10, 1)));
    REQUIRE(waitFor([&]() { return receivedCount == 1; }));
    // The producer process restarts on the same port, with the same pipeline (token)
    listener.reset();
    listener = std::make_unique<PeerLinkListener>(config);
    listener->start();
    stream = listener->registerStream("__p_1", makeToken(1));
    REQUIRE(waitForConsumer(stream, 5s));
    REQUIRE(stream->send(makeBuffer(10, 2)));

    REQUIRE(waitFor([&]() { return receivedCount == 2; }));
    receiver.stop();
    consumer.join();
    REQUIRE(receivedCount == 2);
    REQUIRE(receiver.getConnectionCount() == 2);
}

TEST_CASE("Peer-link receiver stops promptly while waiting") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkReceiver::Config config;
    config.client = clientConfig(listener.getPort(), "__p_1", makeToken(1));
    PeerLinkReceiver receiver(config);
    std::shared_ptr<dai::ADatatype> result = std::make_shared<dai::Buffer>();
    std::thread consumer([&]() { result = receiver.receive(); });
    REQUIRE(waitForConsumer(stream));
    const auto start = std::chrono::steady_clock::now();
    receiver.stop();
    consumer.join();
    REQUIRE(result == nullptr);
    REQUIRE(std::chrono::steady_clock::now() - start < 900ms);
}

TEST_CASE("Peer-link serves two streams at once") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto streamA = listener.registerStream("__p_a", makeToken(1));
    auto streamB = listener.registerStream("__p_b", makeToken(1));
    REQUIRE_THROWS_AS(listener.registerStream("__p_a", makeToken(1)), std::runtime_error);
    REQUIRE_THROWS_AS(listener.registerStream(std::string(dai::peerlink::PEERLINK_MAX_STREAM_NAME_LENGTH + 1, 'a'), makeToken(1)), std::invalid_argument);

    PeerLinkClient clientA(clientConfig(listener.getPort(), "__p_a", makeToken(1)));
    PeerLinkClient clientB(clientConfig(listener.getPort(), "__p_b", makeToken(1)));
    REQUIRE(connectRetrying(clientA) == ConnectStatus::CONNECTED);
    REQUIRE(connectRetrying(clientB) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(streamA));
    REQUIRE(waitForConsumer(streamB));

    constexpr int COUNT = 50;
    std::thread senderA([&]() {
        for(int i = 0; i < COUNT; i++) streamA->send(makeBuffer(64 * 1024, i));
    });
    std::thread senderB([&]() {
        for(int i = 0; i < COUNT; i++) streamB->send(makeBuffer(32 * 1024, 1000 + i));
    });
    for(int i = 0; i < COUNT; i++) {
        auto a = std::dynamic_pointer_cast<dai::Buffer>(clientA.receive());
        auto b = std::dynamic_pointer_cast<dai::Buffer>(clientB.receive());
        REQUIRE(a != nullptr);
        REQUIRE(b != nullptr);
        REQUIRE(a->getSequenceNum() == i);
        REQUIRE(b->getSequenceNum() == 1000 + i);
        REQUIRE(a->getData().size() == 64 * 1024);
        REQUIRE(b->getData().size() == 32 * 1024);
    }
    senderA.join();
    senderB.join();

    listener.unregisterStream(streamA);
    REQUIRE(clientA.receive() == nullptr);
    PeerLinkClient again(clientConfig(listener.getPort(), "__p_a", makeToken(1)));
    REQUIRE(connectRetrying(again) == ConnectStatus::UNKNOWN_STREAM);
}

TEST_CASE("Peer-link endpoints format and parse") {
    REQUIRE(dai::peerlink::formatEndpoint("10.0.0.5", 11494) == "10.0.0.5:11494");
    REQUIRE(dai::peerlink::formatEndpoint("fe80::1", 11494) == "[fe80::1]:11494");
    const auto v4 = dai::peerlink::parseEndpoint("10.0.0.5:11494");
    REQUIRE(v4.has_value());
    REQUIRE(v4->host == "10.0.0.5");
    REQUIRE(v4->port == 11494);
    const auto v6 = dai::peerlink::parseEndpoint("[fe80::1]:1");
    REQUIRE(v6.has_value());
    REQUIRE(v6->host == "fe80::1");
    REQUIRE(v6->port == 1);
    for(const auto* bad : {"10.0.0.5", "10.0.0.5:", ":11494", "10.0.0.5:0", "10.0.0.5:65536", "10.0.0.5:12a", "fe80::1:5", "[fe80::1]5"}) {
        CAPTURE(bad);
        REQUIRE_FALSE(dai::peerlink::parseEndpoint(bad).has_value());
    }
}

TEST_CASE("Peer-link stalled consumer holds up neither another stream nor a new consumer") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stalled = listener.registerStream("__p_stalled", makeToken(1));
    auto other = listener.registerStream("__p_other", makeToken(1));

    // Connected, never reads: XLink lets the producer write a stream's size (5 MiB) ahead, then a send waits
    PeerLinkClient stalledClient(clientConfig(listener.getPort(), "__p_stalled", makeToken(1)));
    REQUIRE(connectRetrying(stalledClient) == ConnectStatus::CONNECTED);
    PeerLinkClient otherClient(clientConfig(listener.getPort(), "__p_other", makeToken(1)));
    REQUIRE(connectRetrying(otherClient) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stalled));
    REQUIRE(waitForConsumer(other));

    std::atomic<bool> stop{false};
    std::atomic<int> sends{0};
    std::thread sender([&]() {
        int i = 0;
        while(!stop) {
            stalled->send(makeBuffer(1024 * 1024, i++));
            sends++;
        }
    });
    // Let the sender block on the consumer that does not read
    std::this_thread::sleep_for(500ms);
    const int sendsWhileStalled = sends;
    std::this_thread::sleep_for(300ms);
    REQUIRE(sends == sendsWhileStalled);

    // The other stream flows meanwhile
    REQUIRE(other->send(makeBuffer(10, 7)));
    auto received = std::dynamic_pointer_cast<dai::Buffer>(otherClient.receive());
    REQUIRE(received != nullptr);
    REQUIRE(received->getSequenceNum() == 7);

    // A new consumer of the stalled stream takes over at once, and gets messages
    const auto start = std::chrono::steady_clock::now();
    PeerLinkClient newClient(clientConfig(listener.getPort(), "__p_stalled", makeToken(1)));
    REQUIRE(connectRetrying(newClient) == ConnectStatus::CONNECTED);
    REQUIRE(newClient.receive() != nullptr);
    REQUIRE(std::chrono::steady_clock::now() - start < 2s);
    stop = true;
    newClient.disconnect();
    sender.join();
}

TEST_CASE("Peer-link unregistering a stream unblocks a send to a stalled consumer") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    // Connected, never reads
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    std::atomic<bool> blocked{false};
    std::atomic<bool> finished{false};
    std::thread sender([&]() {
        while(stream->send(makeBuffer(1024 * 1024, 0))) {
            blocked = true;
        }
        finished = true;
    });
    std::this_thread::sleep_for(1s);
    REQUIRE_FALSE(finished);
    const auto start = std::chrono::steady_clock::now();
    listener.unregisterStream(stream);  // what PeerLinkOut does when the node stops
    sender.join();
    REQUIRE(std::chrono::steady_clock::now() - start < 1s);
    REQUIRE(blocked);
}

TEST_CASE("Peer-link consumer skips an address that another device took over") {
    // Another device's listener now answers at the producer's first address, even with a stream of the same name and
    // token (a stale session of the same pipeline)
    auto otherConfig = listenerConfig();
    otherConfig.listenerId = "other-device";
    PeerLinkListener other(otherConfig);
    other.start();
    auto otherStream = other.registerStream("__p_1", makeToken(1));
    // An XLink server that closes every link without a reply (a broken handshake)
    const auto brokenPort = freePort();
    FakeProducer broken(brokenPort, [](const dai::peerlink::LinkHandle& link) {
        // Keepalive also makes the link stop when the consumer closes it first
        XLinkSetKeepAlive(link.id, 2000);
        dai::peerlink::closeLink(link);
    });
    PeerLinkListener producer(listenerConfig());
    producer.start();
    auto stream = producer.registerStream("__p_1", makeToken(1));
    REQUIRE(probeRetrying(other.getPort()).has_value());
    REQUIRE(probeRetrying(producer.getPort()).has_value());

    auto config = clientConfig(producer.getPort(), "__p_1", makeToken(1));
    config.endpoints = {dai::peerlink::formatEndpoint("127.0.0.1", other.getPort()),
                        dai::peerlink::formatEndpoint("127.0.0.1", brokenPort),
                        dai::peerlink::formatEndpoint("127.0.0.1", producer.getPort())};
    SECTION("with the producer's listener id the consumer moves on to the producer") {
        config.listenerId = LISTENER_ID;
        PeerLinkClient client(config);
        std::string detail;
        REQUIRE(connectRetrying(client, &detail) == ConnectStatus::CONNECTED);
        REQUIRE(client.getEndpoint() == config.endpoints[2]);
    }
    SECTION("without it the first listener that answers decides") {
        PeerLinkClient client(config);
        REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
        REQUIRE(client.getEndpoint() == config.endpoints[0]);
    }
}

TEST_CASE("Peer-link producer drops a MessageGroup with an empty part and keeps the consumer") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    auto group = std::make_shared<dai::MessageGroup>();
    group->add("a", makeBuffer(10, 1));
    group->add("missing", nullptr);
    REQUIRE_FALSE(stream->send(group));
    REQUIRE(stream->hasConsumer());
    REQUIRE(stream->send(makeBuffer(10, 2)));
    auto next = std::dynamic_pointer_cast<dai::Buffer>(client.receive());
    REQUIRE(next != nullptr);
    REQUIRE(next->getSequenceNum() == 2);
}

namespace {

// Claims more bytes than one peer-link packet may carry, without holding them: the producer has to drop the message
// before it reads a single byte
class OversizedMemory : public dai::Memory {
   public:
    dai::span<std::uint8_t> getData() override {
        return {bytes.data(), SIZE};
    }
    dai::span<const std::uint8_t> getData() const override {
        return {bytes.data(), SIZE};
    }
    std::size_t getMaxSize() const override {
        return SIZE;
    }
    std::size_t getOffset() const override {
        return 0;
    }
    void setSize(std::size_t /*size*/) override {}

   private:
    static constexpr std::size_t SIZE = dai::peerlink::PEERLINK_MAX_PAYLOAD_SIZE + 1;
    std::array<std::uint8_t, 1> bytes{};
};

}  // namespace

TEST_CASE("Peer-link producer drops a message above the size limit and keeps the consumer") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    PeerLinkClient client(clientConfig(listener.getPort(), "__p_1", makeToken(1)));
    REQUIRE(connectRetrying(client) == ConnectStatus::CONNECTED);
    REQUIRE(waitForConsumer(stream));

    auto oversized = std::make_shared<dai::Buffer>();
    oversized->data = std::make_shared<OversizedMemory>();
    SECTION("a message") {
        REQUIRE_FALSE(stream->send(oversized));
    }
    SECTION("a MessageGroup part") {
        auto group = std::make_shared<dai::MessageGroup>();
        group->add("a", makeBuffer(10, 1));
        group->add("b", oversized);
        REQUIRE_FALSE(stream->send(group));
    }
    // Nothing of it was sent, the link carries on
    REQUIRE(stream->hasConsumer());
    REQUIRE(stream->getStats().dropped == 1);
    REQUIRE(stream->send(makeBuffer(10, 2)));
    auto next = std::dynamic_pointer_cast<dai::Buffer>(client.receive());
    REQUIRE(next != nullptr);
    REQUIRE(next->getSequenceNum() == 2);
}

TEST_CASE("Peer-link receiver backs off when connections break before the first message") {
    // A producer that accepts every consumer, then writes a packet that does not parse
    const auto port = freePort();
    FakeProducer producer(port, [](const dai::peerlink::LinkHandle& link) {
        dai::peerlink::Reply reply;
        reply.listenerId = LISTENER_ID;
        if(answerHello(link, reply) != INVALID_STREAM_ID) {
            const auto data = XLinkOpenStream(link.id, "__p_1", 1024);
            const std::array<std::uint8_t, 4> garbage{1, 2, 3, 4};
            if(data != INVALID_STREAM_ID) XLinkWriteData(data, garbage.data(), static_cast<int>(garbage.size()));
        }
        // The consumer closes the link when it cannot parse the packet; wait for that, then make sure
        dai::peerlink::closeLink(link);
    });

    PeerLinkReceiver::Config config;
    config.client = clientConfig(port, "__p_1", makeToken(1));
    config.minRetryInterval = 100ms;
    config.maxRetryInterval = 400ms;
    PeerLinkReceiver receiver(config);
    std::shared_ptr<dai::ADatatype> result = std::make_shared<dai::Buffer>();
    std::thread consumer([&]() { result = receiver.receive(); });
    std::this_thread::sleep_for(1500ms);
    receiver.stop();
    consumer.join();

    REQUIRE(result == nullptr);
    // Back-off of 100, 200, 400, 400 ms... gives about 6 connections in 1.5 s; without it there would be hundreds
    CAPTURE(producer.accepted.load());
    REQUIRE(producer.accepted >= 2);
    REQUIRE(producer.accepted <= 10);
}

TEST_CASE("Peer-link receiver follows a producer that comes back at another address") {
    PeerLinkListener listener(listenerConfig());
    listener.start();
    auto stream = listener.registerStream("__p_1", makeToken(1));
    REQUIRE(probeRetrying(listener.getPort()).has_value());

    // Built for an address that is gone; long retry intervals, so only the endpoint update can make it quick
    PeerLinkReceiver::Config config;
    config.client = clientConfig(freePort(), "__p_1", makeToken(1));
    config.minRetryInterval = 2000ms;
    config.maxRetryInterval = 5000ms;
    PeerLinkReceiver receiver(config);
    std::shared_ptr<dai::ADatatype> received;
    std::thread consumer([&]() { received = receiver.receive(); });
    std::this_thread::sleep_for(300ms);
    REQUIRE_FALSE(receiver.isConnected());

    const auto start = std::chrono::steady_clock::now();
    receiver.setEndpoints({dai::peerlink::formatEndpoint("127.0.0.1", listener.getPort())});
    REQUIRE(waitForConsumer(stream, 1500ms));
    REQUIRE(std::chrono::steady_clock::now() - start < 1s);
    REQUIRE(stream->send(makeBuffer(10, 1)));
    consumer.join();
    REQUIRE(received != nullptr);
}
