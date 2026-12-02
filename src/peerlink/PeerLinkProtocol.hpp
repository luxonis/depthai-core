#pragma once

// Peer-link: direct device-to-device transport for cross-device links (see Pipeline::setCrossDeviceLinkMode).
//
// The transport is XLink over TCP/IP. The producing device runs one XLink server per process (PeerLinkListener). A
// consuming device connects to it as an XLink client and opens the control stream PEERLINK_CONTROL_STREAM, where it
// writes a Hello that names the stream it wants and the pipeline token, and reads a Reply (both JSON). After an OK
// reply, the producer writes the messages of the stream on an XLink stream of that name, in the same packets as
// XLinkOut writes them to the host (data || metadata || datatype || metadata size || marker, see
// StreamMessageParser). A MessageGroup is the group packet, then one packet per part, in the order of
// MessageGroup::group. Both ends turn on XLink keepalive, so a dead peer brings the link down.
//
// This header has no XLink code, so the host library can plan links on every platform.

#include <array>
#include <cstddef>
#include <cstdint>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>
#include <vector>

namespace dai {
namespace peerlink {

/// Version of the protocol. Both ends and the host must use the same version.
/// Version 1 was a TCP protocol of its own, version 2 is XLink.
constexpr std::uint16_t PEERLINK_PROTOCOL_VERSION = 2;
/// TCP port of the peer-link XLink server on a device
constexpr std::uint16_t PEERLINK_DEFAULT_PORT = 11494;

constexpr std::size_t PEERLINK_TOKEN_SIZE = 16;
/// Random value generated per pipeline build; keeps stale sessions and other pipelines apart. Not a security boundary.
using Token = std::array<std::uint8_t, PEERLINK_TOKEN_SIZE>;

/// XLink stream of the handshake, on each peer link
constexpr const char* PEERLINK_CONTROL_STREAM = "__peerlink";
/// Largest Hello or Reply
constexpr std::size_t PEERLINK_MAX_CONTROL_MESSAGE_SIZE = 4096;
/// XLink stream names are at most this long (MAX_STREAM_NAME_LENGTH - 1)
constexpr std::size_t PEERLINK_MAX_STREAM_NAME_LENGTH = 51;
constexpr std::size_t PEERLINK_MAX_LISTENER_ID_LENGTH = 255;
/// Upper bound for one packet (a 48 MP RGB frame is 144 MiB)
constexpr std::uint64_t PEERLINK_MAX_PAYLOAD_SIZE = std::uint64_t{256} << 20;

enum class ReplyStatus : std::uint8_t {
    OK = 0,
    /// The producer has no stream with this name (yet). The consumer retries.
    RETRY_UNKNOWN_STREAM = 1,
    /// The stream exists but belongs to another pipeline build
    BAD_TOKEN = 2,
    /// The versions differ; the reply carries the producer's version
    BAD_VERSION = 3,
};

struct Hello {
    std::uint16_t version = PEERLINK_PROTOCOL_VERSION;
    /// Only checks that a listener answers, and which one; streamName and token are not used
    bool probe = false;
    Token token{};
    std::string streamName;
    /// Who connects, for the producer's log (the consuming device's serial number); may be empty
    std::string consumerId;
};

struct Reply {
    ReplyStatus status = ReplyStatus::OK;
    std::uint16_t version = PEERLINK_PROTOCOL_VERSION;
    /// Identifies the listener, so a consumer can tell the producer from another device at the same address
    std::string listenerId;
};

/// What a device reports about its peer-link listener (RPC getPeerLinkInfo)
struct PeerLinkInfo {
    std::uint16_t protocolVersion = 0;
    std::uint16_t port = 0;
    /// IPv4 addresses of the device's network interfaces, without loopback
    std::vector<std::string> addresses;
    /// Identifies the listener in probe replies, so a probe can tell the producer from another device at the same address
    std::string listenerId;
};

nlohmann::json toJson(const Hello& hello);
/// @throws std::runtime_error when a required field is missing or has the wrong type
Hello helloFromJson(const nlohmann::json& json);

nlohmann::json toJson(const Reply& reply);
/// @throws std::runtime_error when a required field is missing or has the wrong type
Reply replyFromJson(const nlohmann::json& json);

const char* toString(ReplyStatus status);

nlohmann::json toJson(const PeerLinkInfo& info);
/// @throws std::runtime_error when a required field is missing or has the wrong type
PeerLinkInfo peerLinkInfoFromJson(const nlohmann::json& json);

/// The token as 32 lowercase hex digits
std::string tokenToHex(const Token& token);
/// @throws std::runtime_error when the text is not 32 hex digits
Token tokenFromHex(const std::string& hex);

struct Endpoint {
    std::string host;
    std::uint16_t port = 0;
};

/// "host:port", or "[host]:port" for an IPv6 address
std::string formatEndpoint(const std::string& host, std::uint16_t port);
/// Parses "host:port" or "[ipv6]:port"; std::nullopt when malformed
std::optional<Endpoint> parseEndpoint(const std::string& endpoint);

}  // namespace peerlink
}  // namespace dai
