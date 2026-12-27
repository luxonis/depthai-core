#include <catch2/catch_all.hpp>
#include <cstdint>
#include <deque>
#include <numeric>
#include <stdexcept>
#include <string>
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
    device.handle("sum", [&](std::vector<int> numbers) {
        const int sum = std::accumulate(numbers.begin(), numbers.end(), 0);
        return rvc4 ? nlohmann::json{true, "", sum} : nlohmann::json(sum);
    });
    device.handle("get", [](int value) { return value; });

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
    for(int value = 100; value < 103; ++value) CHECK(client.call("get", value).as<int>() == value);
    CHECK(answers.empty());
}
