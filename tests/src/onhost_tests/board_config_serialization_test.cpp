#include <algorithm>
#include <catch2/catch_all.hpp>
#include <cstdint>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "depthai/common/DeviceModelInfo.hpp"
#include "depthai/device/BoardConfig.hpp"
#include "utility/Sha256.hpp"

namespace {

std::string sha256(const std::string& data) {
    dai::utility::Sha256 hash;
    hash.update(data.data(), data.size());
    return hash.finalHex();
}

std::string patternBytes(std::size_t size) {
    std::string data(size, '\0');
    for(std::size_t i = 0; i < size; ++i) data[i] = static_cast<char>(i % 251);
    return data;
}

}  // namespace

TEST_CASE("Production board configuration survives firmware serialization", "[BoardConfig]") {
    dai::BoardConfig config;
    config.network.forceEnable = true;
    config.network.mtu = 1400;
    config.emmc = true;
    config.eepromData.emplace();
    config.eepromData->boardName = "test-board";
    config.eepromData->boardOptions = 42;
    config.eepromData->cameraData[dai::CameraBoardSocket::CAM_A].width = 1920;

    dai::BoardConfig decoded;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(config), decoded));
    REQUIRE(decoded.network.forceEnable);
    REQUIRE(decoded.network.mtu == 1400);
    REQUIRE(decoded.emmc.value_or(false));
    REQUIRE(decoded.eepromData.has_value());
    REQUIRE(decoded.eepromData->version == config.eepromData->version);
    REQUIRE(decoded.eepromData->boardName == "test-board");
    REQUIRE(decoded.eepromData->boardOptions == 42);
    REQUIRE(decoded.eepromData->cameraData.at(dai::CameraBoardSocket::CAM_A).width == 1920);
}

TEST_CASE("Default board configuration keeps production overrides disabled", "[BoardConfig]") {
    const dai::BoardConfig config;
    dai::BoardConfig decoded;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(config), decoded));
    REQUIRE_FALSE(decoded.network.forceEnable);
    REQUIRE_FALSE(decoded.eepromData.has_value());
    REQUIRE_FALSE(decoded.emmc.has_value());
}

TEST_CASE("Network configuration preserves existing aggregate initialization", "[BoardConfig]") {
    const dai::BoardConfig::Network config{1400, false};
    REQUIRE(config.mtu == 1400);
    REQUIRE_FALSE(config.xlinkTcpNoDelay);
    REQUIRE_FALSE(config.forceEnable);
}

TEST_CASE("SHA-256 gives the NIST FIPS 180-4 example digests", "[Sha256]") {
    REQUIRE(sha256("") == "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
    REQUIRE(sha256("abc") == "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
    REQUIRE(sha256("abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq") == "248d6a61d20638b8e5c026930c3e6039a33ce45964ff2167f6ecedd419db06c1");
    REQUIRE(sha256("abcdefghbcdefghicdefghijdefghijkefghijklfghijklmghijklmnhijklmnoijklmnopjklmnopqklmnopqrlmnopqrsmnopqrstnopqrstu")
            == "cf5b16a778af8380036ce59e7b0492370b249b11e8f07a51afac45037afee9d1");
    REQUIRE(sha256(std::string(1000000, 'a')) == "cdc76e5c9914fb9281a1c7e284d73e67f1809a48a497200e046d39ccc7112cd0");
}

TEST_CASE("SHA-256 pads messages at the block boundaries", "[Sha256]") {
    const std::vector<std::pair<std::size_t, std::string>> expected = {
        {55, "463eb28e72f82e0a96c0a4cc53690c571281131f672aa229e0d45ae59b598b59"},
        {56, "da2ae4d6b36748f2a318f23e7ab1dfdf45acdc9d049bd80e59de82a60895f562"},
        {63, "29af2686fd53374a36b0846694cc342177e428d1647515f078784d69cdb9e488"},
        {64, "fdeab9acf3710362bd2658cdc9a29e8f9c757fcf9811603a8c447cd1d9151108"},
        {65, "4bfd2c8b6f1eec7a2afeb48b934ee4b2694182027e6d0fc075074f2fabb31781"},
        {119, "da18797ed7c3a777f0847f429724a2d8cd5138e6ed2895c3fa1a6d39d18f7ec6"},
        {120, "f52b23db1fbb6ded89ef42a23ce0c8922c45f25c50b568a93bf1c075420bbb7c"},
        {128, "471fb943aa23c511f6f72f8d1652d9c880cfa392ad80503120547703e56a2be5"},
    };
    for(const auto& [size, digest] : expected) {
        INFO("size " << size);
        REQUIRE(sha256(patternBytes(size)) == digest);
    }
}

TEST_CASE("SHA-256 gives the same digest for split input and for a stream", "[Sha256]") {
    const auto data = patternBytes(200000);
    const auto expected = sha256(data);

    for(const std::size_t chunk : {1, 3, 63, 64, 65, 4096}) {
        INFO("chunk " << chunk);
        dai::utility::Sha256 hash;
        for(std::size_t offset = 0; offset < data.size(); offset += chunk) {
            hash.update(data.data() + offset, std::min(chunk, data.size() - offset));
        }
        REQUIRE(hash.finalHex() == expected);
    }

    std::istringstream stream(data);
    dai::utility::Sha256 hash;
    hash.update(stream);
    REQUIRE(hash.finalHex() == expected);
    REQUIRE(hash.finalHex() == sha256(""));
}

TEST_CASE("DeviceModelInfo serialization roundtrip", "[DeviceModelInfo]") {
    dai::DeviceModelInfo info;
    info.model = dai::DeviceModelZoo::NEURAL_DEPTH_768X480;
    info.assets.push_back({"/etc/models/model.dlc", 18328007, sha256("model")});
    info.assets.push_back({"/etc/models/model_udo.so", std::uint64_t{1} << 40, sha256("udo")});

    const nlohmann::json json = info;
    const auto fromJson = json.get<dai::DeviceModelInfo>();
    const auto fromMsgpack = nlohmann::json::from_msgpack(nlohmann::json::to_msgpack(json)).get<dai::DeviceModelInfo>();

    dai::DeviceModelInfo fromNop;
    dai::utility::deserialize(dai::utility::serialize(info), fromNop);

    for(const auto& result : {fromJson, fromMsgpack, fromNop}) {
        REQUIRE(result.model == info.model);
        REQUIRE(result.assets.size() == info.assets.size());
        for(std::size_t i = 0; i < info.assets.size(); ++i) {
            REQUIRE(result.assets[i].path == info.assets[i].path);
            REQUIRE(result.assets[i].size == info.assets[i].size);
            REQUIRE(result.assets[i].sha256 == info.assets[i].sha256);
        }
    }
}
