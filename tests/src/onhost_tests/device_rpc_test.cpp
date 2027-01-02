#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdint>
#include <deque>
#include <mutex>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "device/DeviceRpcClient.hpp"
#include "device/RpcExchange.hpp"
#include "nanorpc/core/client.h"
#include "nanorpc/core/server.h"
#include "nanorpc/packer/nlohmann_msgpack.h"

namespace {

using Packer = nanorpc::packer::nlohmann_msgpack;
using Buffer = nanorpc::core::type::buffer;

struct MockRpc {
    nanorpc::core::server<Packer> device;
    std::deque<Buffer> lateAnswers;
    std::deque<Buffer> answers;
    bool busy = false;
    bool failWrite = false;
    int writes = 0;
    dai::RpcExchange exchange;
    nanorpc::core::client<Packer> client;

    MockRpc()
        : client([this](Buffer request) { return exchange.call(std::move(request), [this](const Buffer& data) { write(data); }, [this] { return read(); }); }) {
    }

    MockRpc(const MockRpc&) = delete;
    MockRpc& operator=(const MockRpc&) = delete;

    void write(const Buffer& data) {
        ++writes;
        if(failWrite) throw std::runtime_error("write limit");
        (busy ? lateAnswers : answers).push_back(device.execute(data));
    }

    Buffer read() {
        if(answers.empty()) throw std::runtime_error("read limit");
        auto answer = std::move(answers.front());
        answers.pop_front();
        return answer;
    }

    bool sync() {
        return exchange.sync([this](const Buffer& data) { write(data); }, [this] { return read(); });
    }
};

}  // namespace

TEST_CASE("Device RPC gives each call its own answer after calls that hit the read limit", "[rpc]") {
    MockRpc rpc;
    const bool rvc4 = GENERATE(false, true);
    rpc.device.handle("get", [&](int value) { return rvc4 ? nlohmann::json{true, "", value} : nlohmann::json(value); });

    const bool answersComeLate = GENERATE(true, false);
    const int timeouts = GENERATE(1, 3);
    CAPTURE(rvc4, answersComeLate, timeouts);

    rpc.busy = true;
    for(int i = 0; i < timeouts; ++i) REQUIRE_THROWS_AS(rpc.client.call("get", i), std::runtime_error);
    rpc.busy = false;
    if(answersComeLate) rpc.answers = rpc.lateAnswers;
    for(int value = 100; value < 103; ++value) {
        if(rvc4) {
            auto [ok, err, result] = rpc.client.call("get", value).as<std::tuple<bool, std::string, int>>();
            CHECK(ok);
            CHECK(err.empty());
            CHECK(result == value);
        } else {
            CHECK(rpc.client.call("get", value).as<int>() == value);
        }
    }
    CHECK(rpc.answers.empty());
}

TEST_CASE("Device RPC fence does not collide with matching payloads or fence text", "[rpc]") {
    MockRpc rpc;
    rpc.device.handle("getInt", [](int value) { return value; });
    rpc.device.handle("getTuple", [](int value) { return std::make_tuple(true, std::string{}, value); });
    rpc.device.handle("getString", [](std::string value) { return value; });
    rpc.device.handle("getBytes", [](std::vector<std::uint8_t> value) { return value; });

    const Buffer fencePacket = rpc.device.execute(Packer{}.pack(std::uint32_t{2}).to_buffer());
    rpc.busy = true;
    REQUIRE_THROWS_AS(rpc.client.call("getInt", 2), std::runtime_error);
    REQUIRE_THROWS_AS(rpc.client.call("getTuple", 2), std::runtime_error);
    REQUIRE_THROWS_AS(rpc.client.call("getString", std::string("[nanorpc::core::server::execute] Unsupported protocol version \"2\".")), std::runtime_error);
    REQUIRE_THROWS_AS(rpc.client.call("getBytes", fencePacket), std::runtime_error);
    rpc.busy = false;
    rpc.answers = rpc.lateAnswers;

    CHECK(rpc.client.call("getInt", 42).as<int>() == 42);
    CHECK(rpc.client.call("getInt", 43).as<int>() == 43);
    CHECK(rpc.answers.empty());
}

TEST_CASE("Device RPC write failures do not poison sync state and failed fences recover", "[rpc]") {
    MockRpc rpc;
    int executions = 0;
    rpc.device.handle("get", [&](int value) {
        ++executions;
        return value;
    });

    rpc.failWrite = true;
    REQUIRE_THROWS_AS(rpc.client.call("get", 1), std::runtime_error);
    rpc.failWrite = false;
    rpc.writes = 0;
    REQUIRE(rpc.client.call("get", 2).as<int>() == 2);
    CHECK(rpc.writes == 1);
    CHECK_FALSE(rpc.sync());

    rpc.busy = true;
    REQUIRE_THROWS_AS(rpc.client.call("get", 10), std::runtime_error);
    const int executionsBeforeFailedSync = executions;
    REQUIRE_THROWS_AS(rpc.client.call("get", 20), std::runtime_error);
    CHECK(executions == executionsBeforeFailedSync);

    rpc.busy = false;
    rpc.answers = rpc.lateAnswers;
    REQUIRE(rpc.sync());
    CHECK_FALSE(rpc.sync());
    CHECK(rpc.client.call("get", 30).as<int>() == 30);
    CHECK(rpc.answers.empty());
}

TEST_CASE("RpcReadDeadline shares one budget across reads and rounds sub-ms remainders up", "[rpc]") {
    using namespace std::chrono_literals;
    const auto t0 = std::chrono::steady_clock::time_point{1000ms};

    dai::RpcReadDeadline endless(0);
    CHECK_FALSE(endless.remaining(t0).has_value());
    CHECK_FALSE(endless.remaining(t0 + 60s).has_value());

    dai::RpcReadDeadline bounded(100);
    CHECK(bounded.remaining(t0) == 100ms);
    CHECK(bounded.remaining(t0 + 40ms) == 60ms);
    CHECK(bounded.remaining(t0 + 99ms + 200us) == 1ms);
    CHECK(bounded.remaining(t0 + 100ms) == 0ms);
    CHECK(bounded.remaining(t0 + 150ms) == 0ms);
}

TEST_CASE("runSidebandUpload syncs before spawning and joins on writer or RPC failure", "[rpc]") {
    std::mutex eventsMtx;
    std::vector<std::string> events;
    auto record = [&](std::string event) {
        std::lock_guard<std::mutex> lock(eventsMtx);
        events.push_back(std::move(event));
    };
    int writeErrorHooks = 0;

    dai::runSidebandUpload([&]() { record("sync"); }, [&]() { record("write"); }, [&]() { record("rpc"); }, [&]() { ++writeErrorHooks; });
    REQUIRE(events.size() == 3);
    CHECK(events.front() == "sync");
    CHECK(writeErrorHooks == 0);

    bool writerStarted = false;
    bool rpcStarted = false;
    REQUIRE_THROWS_WITH(
        dai::runSidebandUpload(
            []() { throw std::runtime_error("sync failed"); }, [&]() { writerStarted = true; }, [&]() { rpcStarted = true; }, [&]() { ++writeErrorHooks; }),
        "sync failed");
    CHECK_FALSE(writerStarted);
    CHECK_FALSE(rpcStarted);
    CHECK(writeErrorHooks == 0);

    std::atomic<bool> writerFinished{false};
    REQUIRE_THROWS_WITH(dai::runSidebandUpload([]() {},
                                               [&]() {
                                                   writerFinished = true;
                                                   throw std::runtime_error("write failed");
                                               },
                                               []() {},
                                               [&]() { ++writeErrorHooks; }),
                        "write failed");
    CHECK(writerFinished.load());
    CHECK(writeErrorHooks == 1);

    writerFinished = false;
    REQUIRE_THROWS_WITH(
        dai::runSidebandUpload([]() {}, [&]() { writerFinished = true; }, []() { throw std::runtime_error("rpc failed"); }, [&]() { ++writeErrorHooks; }),
        "rpc failed");
    CHECK(writerFinished.load());
    CHECK(writeErrorHooks == 1);

    writerFinished = false;
    REQUIRE_THROWS_WITH(dai::runSidebandUpload([]() {},
                                               [&]() {
                                                   writerFinished = true;
                                                   throw std::runtime_error("write also failed");
                                               },
                                               []() { throw std::runtime_error("rpc failed"); },
                                               [&]() { ++writeErrorHooks; }),
                        "rpc failed");
    CHECK(writerFinished.load());
    CHECK(writeErrorHooks == 2);
}
