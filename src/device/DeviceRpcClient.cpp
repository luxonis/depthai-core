#include "device/DeviceRpcClient.hpp"

#include <mutex>
#include <nlohmann/json.hpp>
#include <system_error>

#include "depthai/log/LogMessage.hpp"
#include "depthai/xlink/XLinkConstants.hpp"
#include "depthai/xlink/XLinkStream.hpp"
#include "device/DeviceLogger.hpp"
#include "device/RpcExchange.hpp"
#include "utility/Environment.hpp"
#include "utility/Logging.hpp"

namespace dai {

namespace {

std::optional<std::chrono::milliseconds>& rpcTimeoutSlot() {
    thread_local std::optional<std::chrono::milliseconds> timeout;
    return timeout;
}

constexpr unsigned int DEFAULT_RPC_READ_TIMEOUT_MS = 10000;
constexpr unsigned int DEFAULT_RPC_WRITE_TIMEOUT_MS = 0;

unsigned int getRpcReadTimeoutMs() {
    auto currentTimeout = ScopedRpcTimeout::current();
    if(currentTimeout) {
        return static_cast<unsigned int>(currentTimeout->count());
    }

    if(!utility::isEnvSet("DEPTHAI_RPC_READ_TIMEOUT") && utility::getEnvAs<bool>("DEPTHAI_DEBUGGER", false)) {
        return 0;
    }

    return utility::getEnvAs<unsigned int>("DEPTHAI_RPC_READ_TIMEOUT", DEFAULT_RPC_READ_TIMEOUT_MS);
}

unsigned int getRpcWriteTimeoutMs() {
    return utility::getEnvAs<unsigned int>("DEPTHAI_RPC_WRITE_TIMEOUT", DEFAULT_RPC_WRITE_TIMEOUT_MS);
}

}  // namespace

ScopedRpcTimeout::ScopedRpcTimeout(std::optional<std::chrono::milliseconds> timeout) : prev(rpcTimeoutSlot()) {
    rpcTimeoutSlot() = timeout;
}

ScopedRpcTimeout::~ScopedRpcTimeout() {
    rpcTimeoutSlot() = prev;
}

std::optional<std::chrono::milliseconds> ScopedRpcTimeout::current() {
    return rpcTimeoutSlot();
}

class DeviceRpcClient::Session {
   public:
    Session(const std::shared_ptr<XLinkConnection>& connection, DeviceLogger& logger)
        : stream(connection, device::XLINK_CHANNEL_MAIN_RPC, device::XLINK_USB_BUFFER_MAX_SIZE),
          logger(logger),
          client([this](const RpcExchange::Buffer& request) {
              return runExchange<RpcExchange::Buffer>([&](RpcExchange& ex, const auto& write, const auto& read) { return ex.call(request, write, read); });
          }) {}

    ~Session() = default;
    Session(const Session&) = delete;
    Session& operator=(const Session&) = delete;
    Session(Session&&) = delete;
    Session& operator=(Session&&) = delete;

    bool sync() {
        return runExchange<bool>([](RpcExchange& ex, const auto& write, const auto& read) { return ex.sync(write, read); });
    }

    nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>& getClient() {
        return client;
    }

   private:
    template <typename Ret, typename Fn>
    Ret runExchange(Fn&& fn) {
        std::unique_lock<std::mutex> lock(mutex);

        bool writeTimedOut = false;
        const auto write = [&](const RpcExchange::Buffer& data) {
            if(logger.should_log(spdlog::level::trace)) {
                logger.trace("RPC: {}", nlohmann::json::from_msgpack(data).dump());
            }

            const auto writeTimeout = getRpcWriteTimeoutMs();
            if(writeTimeout > 0) {
                const auto success = stream.write(data, std::chrono::milliseconds(writeTimeout));
                if(!success) {
                    writeTimedOut = true;
                    throw std::runtime_error("RPC write timed out in " + std::to_string(writeTimeout) + "ms");
                }
            } else {
                stream.write(data);
            }
        };

        RpcReadDeadline deadline(getRpcReadTimeoutMs());
        const auto read = [&]() {
            const auto remaining = deadline.remaining(std::chrono::steady_clock::now());
            if(!remaining) {
                dai::logger::trace("Endless wait for RPC client.");
                return stream.read();
            }
            if(*remaining <= std::chrono::milliseconds::zero()) {
                throw XLinkReadError(X_LINK_TIMEOUT, stream.getStreamName());
            }
            return stream.read(*remaining);
        };

        try {
            return std::forward<Fn>(fn)(exchange, write, read);
        } catch(const std::exception& e) {
            logger.debug("RPC error: {}", e.what());
            if(writeTimedOut) {
                throw std::system_error(std::make_error_code(std::errc::timed_out), e.what());
            }
            throw std::system_error(std::make_error_code(std::errc::io_error), "Device already closed or disconnected");
        }
    }

    std::mutex mutex;
    XLinkStream stream;
    DeviceLogger& logger;
    RpcExchange exchange;
    nanorpc::core::client<nanorpc::packer::nlohmann_msgpack> client;
};

DeviceRpcClient::DeviceRpcClient(DeviceLogger& logger) : logger(logger) {}

DeviceRpcClient::~DeviceRpcClient() = default;

std::shared_ptr<DeviceRpcClient::Session> DeviceRpcClient::createSession(const std::shared_ptr<XLinkConnection>& connection) {
    return std::make_shared<Session>(connection, logger);
}

void DeviceRpcClient::setSession(std::shared_ptr<Session> newSession) {
    std::atomic_store(&session, std::move(newSession));
}

void DeviceRpcClient::clearSession() {
    std::atomic_store(&session, std::shared_ptr<Session>{});
}

bool DeviceRpcClient::sync() {
    return requireSession()->sync();
}

std::shared_ptr<DeviceRpcClient::Session> DeviceRpcClient::requireSession() const {
    auto activeSession = std::atomic_load(&session);
    if(!activeSession) {
        throw std::system_error(std::make_error_code(std::errc::not_connected), "Device already closed or disconnected");
    }
    return activeSession;
}

nanorpc::core::client<nanorpc::packer::nlohmann_msgpack>& DeviceRpcClient::clientOf(Session& activeSession) {
    return activeSession.getClient();
}

}  // namespace dai
