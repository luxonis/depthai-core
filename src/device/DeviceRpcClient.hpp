#pragma once

#include <chrono>
#include <exception>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <utility>

#include "nanorpc/core/client.h"
#include "nanorpc/packer/nlohmann_msgpack.h"
#include "spdlog/fmt/fmt.h"

namespace dai {

class DeviceLogger;
class XLinkConnection;

class ScopedRpcTimeout {
   public:
    explicit ScopedRpcTimeout(std::optional<std::chrono::milliseconds> timeout);
    ~ScopedRpcTimeout();

    ScopedRpcTimeout(const ScopedRpcTimeout&) = delete;
    ScopedRpcTimeout& operator=(const ScopedRpcTimeout&) = delete;
    ScopedRpcTimeout(ScopedRpcTimeout&&) = delete;
    ScopedRpcTimeout& operator=(ScopedRpcTimeout&&) = delete;

    static std::optional<std::chrono::milliseconds> current();

   private:
    std::optional<std::chrono::milliseconds> prev;
};

class RpcReadDeadline {
   public:
    explicit RpcReadDeadline(unsigned int timeoutMs) : timeoutMs(timeoutMs) {}

    std::optional<std::chrono::milliseconds> remaining(std::chrono::steady_clock::time_point now) {
        if(timeoutMs == 0) {
            return std::nullopt;
        }
        if(!deadline) {
            deadline = now + std::chrono::milliseconds(timeoutMs);
        }
        if(now >= *deadline) {
            return std::chrono::milliseconds::zero();
        }
        return std::chrono::ceil<std::chrono::milliseconds>(*deadline - now);
    }

   private:
    unsigned int timeoutMs;
    std::optional<std::chrono::steady_clock::time_point> deadline;
};

template <typename SyncFn, typename WriteFn, typename RpcFn, typename OnWriteErrorFn>
void runSidebandUpload(SyncFn&& syncFn, WriteFn&& writeFn, RpcFn&& rpcFn, OnWriteErrorFn&& onWriteError) {
    std::forward<SyncFn>(syncFn)();
    std::exception_ptr writeError;
    std::thread writer([&writeFn, &writeError]() {
        try {
            writeFn();
        } catch(...) {
            writeError = std::current_exception();
        }
    });
    try {
        std::forward<RpcFn>(rpcFn)();
    } catch(...) {
        writer.join();
        if(writeError) onWriteError();
        throw;
    }
    writer.join();
    if(writeError) {
        onWriteError();
        std::rethrow_exception(writeError);
    }
}

template <typename SyncFn, typename WriteFn, typename RpcFn>
void runSidebandUpload(SyncFn&& syncFn, WriteFn&& writeFn, RpcFn&& rpcFn) {
    runSidebandUpload(std::forward<SyncFn>(syncFn), std::forward<WriteFn>(writeFn), std::forward<RpcFn>(rpcFn), []() {});
}

class DeviceRpcClient {
   public:
    class Session;

    explicit DeviceRpcClient(DeviceLogger& logger);
    ~DeviceRpcClient();

    DeviceRpcClient(const DeviceRpcClient&) = delete;
    DeviceRpcClient& operator=(const DeviceRpcClient&) = delete;
    DeviceRpcClient(DeviceRpcClient&&) = delete;
    DeviceRpcClient& operator=(DeviceRpcClient&&) = delete;

    std::shared_ptr<Session> createSession(const std::shared_ptr<XLinkConnection>& connection);
    void setSession(std::shared_ptr<Session> session);
    void clearSession();
    bool sync();

    template <typename... Args>
    auto call(std::string name, Args&&... args) {
        auto activeSession = requireSession();
        return clientOf(*activeSession).call(name, nanorpc::core::hash_id(name), std::forward<Args>(args)...);
    }

    template <typename... Args>
    auto call(std::chrono::milliseconds timeout, std::string name, Args&&... args) {
        ScopedRpcTimeout guard(timeout);
        return call(std::move(name), std::forward<Args>(args)...);
    }

    template <typename Ret, typename... Args>
    Ret callChecked(std::string name, Args&&... args) {
        auto [ok, err, value] = call(name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string, Ret>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
        return value;
    }

    template <typename Ret, typename... Args>
    Ret callChecked(std::chrono::milliseconds timeout, std::string name, Args&&... args) {
        ScopedRpcTimeout guard(timeout);
        return callChecked<Ret>(std::move(name), std::forward<Args>(args)...);
    }

    template <typename... Args>
    void callCheckedVoid(std::string name, Args&&... args) {
        auto [ok, err] = call(name, std::forward<Args>(args)...).template as<std::tuple<bool, std::string>>();
        if(!ok) {
            throw std::runtime_error(fmt::format("RPC '{}' failed: {}", name, err));
        }
    }

    template <typename... Args>
    void callCheckedVoid(std::chrono::milliseconds timeout, std::string name, Args&&... args) {
        ScopedRpcTimeout guard(timeout);
        callCheckedVoid(std::move(name), std::forward<Args>(args)...);
    }

   private:
    std::shared_ptr<Session> requireSession() const;
    static nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>& clientOf(Session& activeSession);

    DeviceLogger& logger;
    std::shared_ptr<Session> session;
};

}  // namespace dai
