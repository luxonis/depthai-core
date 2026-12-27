#include <catch2/catch_all.hpp>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "device/RpcExchange.hpp"
#include "nanorpc/core/client.h"
#include "nanorpc/core/server.h"
#include "nanorpc/packer/nlohmann_msgpack.h"

TEST_CASE("Device RPC keeps a uint64 payload separate from the method ID", "[rpc]") {
    using Packer = nanorpc::packer::nlohmann_msgpack;
    nanorpc::core::server<Packer> server;
    std::uint64_t stored = 0;
    server.handle("replayCacheSetLimit", [&](std::uint64_t value) {
        stored = value;
        return true;
    });
    nanorpc::core::client<Packer> client([&](auto request) { return server.execute(std::move(request)); });
    const auto limit = GENERATE(std::uint64_t{0}, std::uint64_t{16} << 30, UINT64_MAX);
    REQUIRE(client.call("replayCacheSetLimit", nanorpc::core::hash_id("replayCacheSetLimit"), limit).as<bool>());
    REQUIRE(stored == limit);
}

TEST_CASE("Device RPC preserves names and argument lists", "[rpc]") {
    using Packer = nanorpc::packer::nlohmann_msgpack;
    nanorpc::core::server<Packer> server;
    server.handle("get", [] { return 7; });
    server.handle("write", [](std::uint64_t offset, std::string text) { return text + std::to_string(offset); });
    server.handle("name", [](std::string text) { return text; });
    nanorpc::core::client<Packer> client([&](auto request) { return server.execute(std::move(request)); });
    REQUIRE(client.call("get").as<int>() == 7);
    REQUIRE(client.call("write", nanorpc::core::hash_id("write"), std::uint64_t{42}, std::string("offset=")).as<std::string>() == "offset=42");
    REQUIRE(client.call("name", std::string("source")).as<std::string>() == "source");
}

TEST_CASE("Device RPC gives each call its own answer after calls that hit the read limit", "[rpc]") {
    using Packer = nanorpc::packer::nlohmann_msgpack;
    using Buffer = nanorpc::core::type::buffer;
    nanorpc::core::server<Packer> device;
    const bool rvc4 = GENERATE(false, true);
    device.handle("get", [&](int value) { return rvc4 ? nlohmann::json{true, "", value} : nlohmann::json(value); });

    const bool answersComeLate = GENERATE(true, false);
    const int timeouts = GENERATE(1, 3);
    CAPTURE(rvc4, answersComeLate, timeouts);
    std::deque<Buffer> lateAnswers;
    std::deque<Buffer> answers;
    bool busy = false;
    dai::RpcExchange exchange;
    nanorpc::core::client<Packer> client([&](Buffer request) {
        return exchange.call(
            std::move(request),
            [&](Buffer data) { (busy ? lateAnswers : answers).push_back(device.execute(std::move(data))); },
            [&] {
                if(answers.empty()) throw std::runtime_error("read limit");
                auto answer = std::move(answers.front());
                answers.pop_front();
                return answer;
            });
    });

    busy = true;
    for(int i = 0; i < timeouts; ++i) REQUIRE_THROWS_AS(client.call("get", i), std::runtime_error);
    busy = false;
    if(answersComeLate) answers = lateAnswers;
    for(int value = 100; value < 103; ++value) {
        if(rvc4) {
            auto [ok, err, result] = client.call("get", value).as<std::tuple<bool, std::string, int>>();
            CHECK(ok);
            CHECK(err.empty());
            CHECK(result == value);
        } else {
            CHECK(client.call("get", value).as<int>() == value);
        }
    }
    CHECK(answers.empty());
}

TEST_CASE("Device RPC fence does not collide with matching payloads or fence text", "[rpc]") {
    using Packer = nanorpc::packer::nlohmann_msgpack;
    using Buffer = nanorpc::core::type::buffer;
    nanorpc::core::server<Packer> device;
    device.handle("getInt", [](int value) { return value; });
    device.handle("getTuple", [](int value) { return std::make_tuple(true, std::string{}, value); });
    device.handle("getString", [](std::string value) { return value; });
    device.handle("getBytes", [](std::vector<std::uint8_t> value) { return value; });

    std::deque<Buffer> lateAnswers;
    std::deque<Buffer> answers;
    bool busy = false;
    dai::RpcExchange exchange;
    nanorpc::core::client<Packer> client([&](Buffer request) {
        return exchange.call(
            std::move(request),
            [&](Buffer data) { (busy ? lateAnswers : answers).push_back(device.execute(std::move(data))); },
            [&] {
                if(answers.empty()) throw std::runtime_error("read limit");
                auto answer = std::move(answers.front());
                answers.pop_front();
                return answer;
            });
    });

    const Buffer fencePacket = device.execute(Packer{}.pack(std::uint32_t{2}).to_buffer());
    busy = true;
    REQUIRE_THROWS_AS(client.call("getInt", 2), std::runtime_error);
    REQUIRE_THROWS_AS(client.call("getTuple", 2), std::runtime_error);
    REQUIRE_THROWS_AS(client.call("getString", std::string("[nanorpc::core::server::execute] Unsupported protocol version \"2\".")), std::runtime_error);
    REQUIRE_THROWS_AS(client.call("getBytes", fencePacket), std::runtime_error);
    busy = false;
    answers = lateAnswers;

    CHECK(client.call("getInt", 42).as<int>() == 42);
    CHECK(client.call("getInt", 43).as<int>() == 43);
    CHECK(answers.empty());
}

TEST_CASE("Device RPC write failures do not poison sync state and failed fences recover", "[rpc]") {
    using Packer = nanorpc::packer::nlohmann_msgpack;
    using Buffer = nanorpc::core::type::buffer;
    nanorpc::core::server<Packer> device;
    int executions = 0;
    device.handle("get", [&](int value) {
        ++executions;
        return value;
    });

    std::deque<Buffer> lateAnswers;
    std::deque<Buffer> answers;
    bool failWrite = false;
    bool busy = false;
    int writes = 0;
    dai::RpcExchange exchange;
    const auto write = [&](Buffer data) {
        ++writes;
        if(failWrite) throw std::runtime_error("write limit");
        (busy ? lateAnswers : answers).push_back(device.execute(std::move(data)));
    };
    const auto read = [&] {
        if(answers.empty()) throw std::runtime_error("read limit");
        auto answer = std::move(answers.front());
        answers.pop_front();
        return answer;
    };
    nanorpc::core::client<Packer> client([&](Buffer request) { return exchange.call(std::move(request), write, read); });

    failWrite = true;
    REQUIRE_THROWS_AS(client.call("get", 1), std::runtime_error);
    failWrite = false;
    writes = 0;
    REQUIRE(client.call("get", 2).as<int>() == 2);
    CHECK(writes == 1);
    CHECK_FALSE(exchange.sync(write, read));

    busy = true;
    REQUIRE_THROWS_AS(client.call("get", 10), std::runtime_error);
    const int executionsBeforeFailedSync = executions;
    REQUIRE_THROWS_AS(client.call("get", 20), std::runtime_error);
    CHECK(executions == executionsBeforeFailedSync);

    busy = false;
    answers = lateAnswers;
    REQUIRE(exchange.sync(write, read));
    CHECK_FALSE(exchange.sync(write, read));
    CHECK(client.call("get", 30).as<int>() == 30);
    CHECK(answers.empty());
}
