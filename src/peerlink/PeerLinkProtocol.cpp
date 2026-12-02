#include "peerlink/PeerLinkProtocol.hpp"

#include <algorithm>
#include <stdexcept>
#include <string_view>

namespace dai {
namespace peerlink {

namespace {

// Runs `parse`, turning a JSON error into std::runtime_error with `what` in front
template <typename Parse>
auto parseJson(const char* what, Parse parse) -> decltype(parse()) {
    try {
        return parse();
    } catch(const nlohmann::json::exception& ex) {
        throw std::runtime_error(std::string("Malformed peer-link ") + what + ": " + ex.what());
    }
}

int hexDigit(char c) {
    if(c >= '0' && c <= '9') return c - '0';
    if(c >= 'a' && c <= 'f') return c - 'a' + 10;
    if(c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

}  // namespace

std::string tokenToHex(const Token& token) {
    static constexpr std::string_view DIGITS = "0123456789abcdef";
    std::string hex;
    hex.reserve(token.size() * 2);
    for(const auto byte : token) {
        hex.push_back(DIGITS[byte >> 4U]);
        hex.push_back(DIGITS[byte & 0x0FU]);
    }
    return hex;
}

Token tokenFromHex(const std::string& hex) {
    Token token{};
    if(hex.size() != token.size() * 2) {
        throw std::runtime_error("Malformed peer-link token");
    }
    for(std::size_t i = 0; i < token.size(); i++) {
        const int high = hexDigit(hex[2 * i]);
        const int low = hexDigit(hex[(2 * i) + 1]);
        if(high < 0 || low < 0) {
            throw std::runtime_error("Malformed peer-link token");
        }
        token[i] = static_cast<std::uint8_t>((high << 4) | low);
    }
    return token;
}

nlohmann::json toJson(const Hello& hello) {
    return nlohmann::json{
        {"version", hello.version},
        {"probe", hello.probe},
        {"token", tokenToHex(hello.token)},
        {"stream", hello.streamName},
        {"consumerId", hello.consumerId},
    };
}

Hello helloFromJson(const nlohmann::json& json) {
    return parseJson("hello", [&json]() {
        Hello hello;
        // The version first: a consumer of another version gets a BAD_VERSION reply, whatever else it sends
        hello.version = json.at("version").get<std::uint16_t>();
        if(hello.version != PEERLINK_PROTOCOL_VERSION) {
            return hello;
        }
        hello.probe = json.at("probe").get<bool>();
        hello.token = tokenFromHex(json.at("token").get<std::string>());
        hello.streamName = json.at("stream").get<std::string>();
        hello.consumerId = json.value("consumerId", std::string());
        return hello;
    });
}

nlohmann::json toJson(const Reply& reply) {
    return nlohmann::json{
        {"status", static_cast<int>(reply.status)},
        {"version", reply.version},
        {"listenerId", reply.listenerId},
    };
}

Reply replyFromJson(const nlohmann::json& json) {
    return parseJson("reply", [&json]() {
        Reply reply;
        const auto status = json.at("status").get<int>();
        if(status < static_cast<int>(ReplyStatus::OK) || status > static_cast<int>(ReplyStatus::BAD_VERSION)) {
            throw std::runtime_error("Malformed peer-link reply: unknown status " + std::to_string(status));
        }
        reply.status = static_cast<ReplyStatus>(status);
        reply.version = json.at("version").get<std::uint16_t>();
        reply.listenerId = json.at("listenerId").get<std::string>();
        return reply;
    });
}

const char* toString(ReplyStatus status) {
    switch(status) {
        case ReplyStatus::OK:
            return "OK";
        case ReplyStatus::RETRY_UNKNOWN_STREAM:
            return "unknown stream";
        case ReplyStatus::BAD_TOKEN:
            return "token mismatch";
        case ReplyStatus::BAD_VERSION:
            return "protocol version mismatch";
    }
    return "unknown status";
}

nlohmann::json toJson(const PeerLinkInfo& info) {
    return nlohmann::json{
        {"protocolVersion", info.protocolVersion},
        {"port", info.port},
        {"addresses", info.addresses},
        {"listenerId", info.listenerId},
    };
}

PeerLinkInfo peerLinkInfoFromJson(const nlohmann::json& json) {
    return parseJson("info", [&json]() {
        PeerLinkInfo info;
        info.protocolVersion = json.at("protocolVersion").get<std::uint16_t>();
        info.port = json.at("port").get<std::uint16_t>();
        info.addresses = json.at("addresses").get<std::vector<std::string>>();
        info.listenerId = json.at("listenerId").get<std::string>();
        return info;
    });
}

std::string formatEndpoint(const std::string& host, std::uint16_t port) {
    if(host.find(':') != std::string::npos) {
        return "[" + host + "]:" + std::to_string(port);
    }
    return host + ":" + std::to_string(port);
}

std::optional<Endpoint> parseEndpoint(const std::string& endpoint) {
    std::string host;
    std::string portString;
    if(!endpoint.empty() && endpoint.front() == '[') {
        const auto close = endpoint.find(']');
        if(close == std::string::npos || close + 1 >= endpoint.size() || endpoint[close + 1] != ':') {
            return std::nullopt;
        }
        host = endpoint.substr(1, close - 1);
        portString = endpoint.substr(close + 2);
    } else {
        const auto colon = endpoint.rfind(':');
        if(colon == std::string::npos || endpoint.find(':') != colon) {
            return std::nullopt;
        }
        host = endpoint.substr(0, colon);
        portString = endpoint.substr(colon + 1);
    }
    if(host.empty() || portString.empty() || portString.size() > 5
       || !std::all_of(portString.begin(), portString.end(), [](char c) { return c >= '0' && c <= '9'; })) {
        return std::nullopt;
    }
    const auto port = std::stoul(portString);
    if(port == 0 || port > 65535) {
        return std::nullopt;
    }
    return Endpoint{host, static_cast<std::uint16_t>(port)};
}

}  // namespace peerlink
}  // namespace dai
