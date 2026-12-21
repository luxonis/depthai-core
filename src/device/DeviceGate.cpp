#include "device/DeviceGate.hpp"

#include <XLink/XLink.h>
#include <XLink/XLinkPublicDefines.h>

// std
#include <fstream>
#include <limits>
#include <optional>
#include <string>

// project
#include "build/version.hpp"
#include "device/Device.hpp"
#include "utility/Environment.hpp"
#include "utility/PimplImpl.hpp"
#include "utility/Platform.hpp"
#include "utility/Resources.hpp"

// libraries
#include "httplib.h"
#include "nlohmann/json.hpp"
#include "spdlog/fmt/fmt.h"
#include "spdlog/spdlog.h"

namespace dai {

DeviceGate::GateImpl::~GateImpl() = default;

static std::string trimTrailing(std::string s) {
    while(!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
    return s;
}

const std::string API_ROOT{"/api/v1"};
const auto sessionsEndpoint = API_ROOT + "/sessions";
const int DEFAULT_PORT{11492};
const int gateTimeout = 2000;
constexpr int RVC2NG_UPLOAD_ACK_TIMEOUT_MS = 10000;

enum USBRequestID_t {
    RESPONSE_OK,
    RESPONSE_ERROR,
    CREATE_SESSION,
    START_SESSION,
    UPLOAD_FWP,
    STOP_SESSION,
    DESTROY_SESSION,
    DELETE_SESSION,
    IS_OKAY,
    GET_VERSION,
    GET_STATE,
    GET_FILE,
};

struct USBRequest_t {
    uint32_t RequestNum;
    uint32_t RequestSize;
};

namespace {
class GateTransaction {
    XLinkGateTransaction* transaction = nullptr;
    XLinkGateOutcome outcome = XLINK_GATE_ABORTED;
    int timeout;
    std::string* error;  // receives the first USB failure, if the caller reports one

    void fail(const char* reason) {
        if(error != nullptr && error->empty()) *error = reason;
    }

   public:
    GateTransaction(const std::string& name, int timeout, std::string* error = nullptr) : timeout(timeout), error(error) {
        if(XLinkGateBegin(name.c_str(), &transaction) != X_LINK_SUCCESS) fail("could not claim the gate USB interface");
    }
    GateTransaction(const GateTransaction&) = delete;
    GateTransaction& operator=(const GateTransaction&) = delete;
    ~GateTransaction() {
        if(transaction) XLinkGateEnd(transaction, outcome);
    }

    void setTimeout(int timeoutMs) {
        timeout = timeoutMs;
    }

    XLinkError_t write(const void* data, size_t size) {
        if(size > static_cast<size_t>(std::numeric_limits<int>::max())) return X_LINK_ERROR;
        const auto rc = XLinkGateTransactionWrite(transaction, data, static_cast<int>(size), timeout);
        if(rc != X_LINK_SUCCESS) fail("gate USB write failed");
        return rc;
    }

    XLinkError_t read(void* data, size_t size) {
        if(size > static_cast<size_t>(std::numeric_limits<int>::max())) return X_LINK_ERROR;
        const auto rc = XLinkGateTransactionRead(transaction, data, static_cast<int>(size), timeout);
        if(rc != X_LINK_SUCCESS) fail("gate USB read failed");
        return rc;
    }

    XLinkError_t readHeader(USBRequest_t& response, bool hasBody, uint32_t maxSize = 1024 * 1024) {
        if(read(&response, sizeof(response)) != X_LINK_SUCCESS) return X_LINK_ERROR;
        if(response.RequestNum == RESPONSE_ERROR && response.RequestSize == 0) {
            complete();
            return X_LINK_SUCCESS;
        }
        if(response.RequestNum != RESPONSE_OK || response.RequestSize > maxSize || (hasBody ? response.RequestSize == 0 : response.RequestSize != 0)) {
            return X_LINK_ERROR;
        }
        return X_LINK_SUCCESS;
    }

    void complete() {
        outcome = XLINK_GATE_COMPLETE;
    }
};
}  // namespace

class DeviceGate::HTTPImpl::Impl {
   public:
    Impl() = default;

    // Default Gate connection
    std::unique_ptr<httplib::Client> cli;
};
DeviceGate::~DeviceGate() {}

static std::vector<uint8_t> getGateFirmware(XLinkPlatform_t platform) {
    switch(platform) {
        case X_LINK_RVC3:
            return Resources::getInstance().getDeviceRVC3Fwp();
        case X_LINK_RVC4:
            return Resources::getInstance().getDeviceRVC4Fwp();
        case X_LINK_RVC2NG:
            return Resources::getInstance().getDeviceRVC2NGFwp();
        case X_LINK_ANY_PLATFORM:
        case X_LINK_MYRIAD_2:
        case X_LINK_MYRIAD_X:
        default:
            throw std::invalid_argument("Unsupported Gate platform");
    }
}

class DeviceGate::FirmwarePackage {
    XLinkPlatform_t platform;
    std::optional<std::vector<uint8_t>> bytes;

   public:
    explicit FirmwarePackage(XLinkPlatform_t platform) : platform(platform) {
        if(platform == X_LINK_RVC2NG) bytes = getGateFirmware(platform);
    }

    const std::vector<uint8_t>& get() {
        if(!bytes) bytes = getGateFirmware(platform);
        return *bytes;
    }
};

DeviceGate::DeviceGate(const DeviceInfo& deviceInfo) : deviceInfo(deviceInfo) {
    if((deviceInfo.state != X_LINK_GATE) && (deviceInfo.state != X_LINK_GATE_SETUP)) {
        throw std::invalid_argument(
            "Device is already used by another application/process. Make sure to close all applications/processes using the device before starting a new one.");
    }
    if(deviceInfo.platform != X_LINK_RVC3 && deviceInfo.platform != X_LINK_RVC4 && deviceInfo.platform != X_LINK_RVC2NG) {
        throw std::invalid_argument("Gate only supports RVC3, RVC4 and RVC2NG platforms");
    }
    this->platform = deviceInfo.platform;
    if(deviceInfo.platform == X_LINK_RVC3) {
        version = DEPTHAI_DEVICE_RVC3_VERSION;
    } else if(deviceInfo.platform == X_LINK_RVC4) {
        version = DEPTHAI_DEVICE_RVC4_VERSION;
    } else if(deviceInfo.platform == X_LINK_RVC2NG) {
        version = DEPTHAI_DEVICE_RVC2NG_VERSION;
    } else {
        throw std::runtime_error("Unknown platform");  // Should never happen
    }

    if(deviceInfo.protocol == X_LINK_USB_EP) {
        impl = std::make_shared<USBImpl>(deviceInfo, gateTimeout);
    } else {
        impl = std::make_shared<HTTPImpl>(deviceInfo);
    }
}

DeviceGate::HTTPImpl::HTTPImpl(DeviceInfo deviceInfo) {
    // Discover and connect
    pimpl->cli = std::make_unique<httplib::Client>(deviceInfo.name, DEFAULT_PORT);
    pimpl->cli->set_read_timeout(60);  // 60 seconds timeout to allow for compressing the crash dumps without async
    // pimpl->cli->set_connection_timeout(2);
#ifdef SO_NOSIGPIPE
    // cpp-httplib sends with flags 0. On macOS, a send on a gate connection that the peer reset raises SIGPIPE,
    // which ends the process. With SO_NOSIGPIPE the send fails with EPIPE and the request gets no response.
    pimpl->cli->set_socket_options([](socket_t sock) {
        int enable = 1;
        setsockopt(sock, SOL_SOCKET, SO_NOSIGPIPE, &enable, sizeof(enable));
    });
#endif
}

DeviceGate::USBImpl::USBImpl(const DeviceInfo& deviceInfo, int timeout) : deviceInfo(deviceInfo), timeout(timeout) {}

bool DeviceGate::isOkay() {
    return impl->isOkay();
}

bool DeviceGate::HTTPImpl::isOkay() {
    auto res = pimpl->cli->Get("/api/v1/status");
    return nlohmann::json::parse(res->body)["status"].get<bool>();
}

bool DeviceGate::USBImpl::isOkay() {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = IS_OKAY;
    request.RequestSize = 0;
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, true) == X_LINK_ERROR) {
        return false;
    }

    if(request.RequestNum == RESPONSE_ERROR) {
        return false;
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return {};
    }

    bool result = nlohmann::json::parse(respBuffer)["status"].get<bool>();

    transaction.complete();
    return result;
}

Version DeviceGate::getVersion() {
    return impl->getVersion();
}

Version DeviceGate::HTTPImpl::getVersion() {
    httplib::Result res = pimpl->cli->Get("/api/v1/version");
    if(res && res->status == 200) {
        auto versionStr = nlohmann::json::parse(res->body)["version_gate"].get<std::string>();
        return Version{versionStr};
    }
    return Version{0, 0, 0};
}

Version DeviceGate::USBImpl::getVersion() {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = GET_VERSION;
    request.RequestSize = 0;
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return {0, 0, 0};
    }

    if(transaction.readHeader(request, true) == X_LINK_ERROR) {
        return {0, 0, 0};
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        return Version{0, 0, 0};
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return {0, 0, 0};
    }

    auto result = nlohmann::json::parse(respBuffer)["version_gate"].get<std::string>();

    transaction.complete();
    return Version{result};
}

DeviceGate::VersionInfo DeviceGate::getAllVersion() {
    return impl->getAllVersion();
}

DeviceGate::VersionInfo DeviceGate::HTTPImpl::getAllVersion() {
    httplib::Result res = pimpl->cli->Get("/api/v1/version");
    if(res && res->status == 200) {
        auto result = nlohmann::json::parse(res->body);

        VersionInfo info;
        info.gate = result.value("version_gate", "");
        info.os = result.value("version_os", "");
        return info;
    }
    return {};
}

DeviceGate::VersionInfo DeviceGate::USBImpl::getAllVersion() {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = GET_VERSION;
    request.RequestSize = 0;
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return {};
    }

    if(transaction.readHeader(request, true) == X_LINK_ERROR) {
        return {};
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        return {};
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return {};
    }
    auto result = nlohmann::json::parse(respBuffer);

    VersionInfo info;
    info.gate = result.value("version_gate", "");
    info.os = result.value("version_os", "");
    transaction.complete();
    return info;
}

bool DeviceGate::createSession(bool exclusive, std::optional<std::chrono::milliseconds> watchdogTimeout) {
    FirmwarePackage firmware(platform);
    return impl->createSession(version, exclusive, watchdogTimeout, firmware, sessionId, sessionCreated);
}

bool DeviceGate::HTTPImpl::createSession(std::string version,
                                         bool exclusive,
                                         std::optional<std::chrono::milliseconds> watchdogTimeout,
                                         FirmwarePackage& firmware,
                                         std::string& sessionId,
                                         std::atomic_bool& sessionCreated) {
    lastError.clear();

    nlohmann::json createSessionBody = {{"name", "depthai_session"},
                                        // {"fwp_checksum", fwpChecksum},
                                        {"fwp_version", version},
                                        {"library_version", build::VERSION},
                                        {"protected", exclusive},
                                        {"stop_qmmf_server", true}};
    if(watchdogTimeout) createSessionBody["watchdog_timeout_ms"] = watchdogTimeout->count();

    spdlog::debug("DeviceGate createSession: {}", createSessionBody.dump());

    if(auto res = pimpl->cli->Post(sessionsEndpoint.c_str(), createSessionBody.dump(), "application/json")) {
        // Parse response
        if(res->status != 200) {
            lastError = fmt::format("DeviceGate createSession not successful - status: {}, error: {}", res->status, trimTrailing(res->body));
            spdlog::warn(lastError);
            return false;
        }
        auto resp = nlohmann::json::parse(res->body);
        spdlog::debug("DeviceGate createSession response: {}", resp.dump());

        // Retrieve sessionId
        sessionId = resp["id"];
        bool fwpExists = resp["fwp_exists"].get<bool>();

        if(!fwpExists) {
            const auto& package = firmware.get();
            // TODO(themarpe) - Inefficient
            httplib::MultipartFormDataItems items = {
                {"file", std::string(package.begin(), package.end()), "depthai-device-kb-fwp.tar.xz", "application/octet-stream"},
            };

            std::string url = fmt::format("{}/{}/fwp", sessionsEndpoint, sessionId);
            if(auto res = pimpl->cli->Post(url.c_str(), items)) {
                if(res.value().status == 200) {
                    spdlog::debug("DeviceGate upload fwp successful");
                    sessionCreated = true;
                    return true;
                } else {
                    lastError = fmt::format("DeviceGate upload fwp not successful - status: {}, error: {}", res.value().status, trimTrailing(res.value().body));
                    spdlog::warn(lastError);
                    return false;
                }

            } else {
                lastError = "DeviceGate upload fwp not successful - got no response";
                spdlog::warn(lastError);
                return false;
            }
        }
        sessionCreated = true;
        return true;
    } else {
        lastError = "DeviceGate createSession not successful - got no response";
        spdlog::warn(lastError);
    }
    return false;
}

bool DeviceGate::USBImpl::createSession(std::string version,
                                        bool exclusive,
                                        std::optional<std::chrono::milliseconds> watchdogTimeout,
                                        FirmwarePackage& firmware,
                                        std::string& sessionId,
                                        std::atomic_bool& sessionCreated) {
    lastError.clear();
    GateTransaction transaction(deviceInfo.name, timeout, &lastError);

    nlohmann::json createSessionBody = {{"name", "depthai_session"},
                                        // {"fwp_checksum", fwpChecksum},
                                        {"fwp_version", version},
                                        {"library_version", build::VERSION},
                                        {"protected", exclusive}};
    if(watchdogTimeout) createSessionBody["watchdog_timeout_ms"] = watchdogTimeout->count();

    auto createSessionBodyStr = createSessionBody.dump();
    spdlog::debug("DeviceGate createSession: {}", createSessionBodyStr);
    USBRequest_t request;
    request.RequestNum = CREATE_SESSION;
    request.RequestSize = static_cast<uint32_t>(createSessionBodyStr.size());
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }
    if(transaction.write(createSessionBodyStr.c_str(), createSessionBodyStr.size()) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, true) == X_LINK_ERROR) {
        return false;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        lastError = "DeviceGate createSession refused by the gate - another client can be using the device";
        spdlog::warn(lastError);
        return false;
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return false;
    }
    auto resp = nlohmann::json::parse(respBuffer);
    spdlog::debug("DeviceGate createSession response: {}", resp.dump());

    // Retrieve sessionId
    sessionId = resp["id"];
    bool fwpExists = resp["fwp_exists"].get<bool>();

    if(!fwpExists) {
        const auto& package = firmware.get();
        const auto sessionIdLen = static_cast<uint32_t>(sessionId.size());
        const auto packageSize = static_cast<uint64_t>(package.size());
        const auto payloadSize = static_cast<uint64_t>(sizeof(uint32_t)) + sessionIdLen + packageSize;
        if(payloadSize > std::numeric_limits<uint32_t>::max()) {
            lastError = fmt::format("DeviceGate upload fwp payload too large: {}", payloadSize);
            spdlog::error(lastError);
            return false;
        }

        request.RequestNum = UPLOAD_FWP;
        request.RequestSize = static_cast<uint32_t>(payloadSize);
        if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
            return false;
        }
        if(transaction.write(&sessionIdLen, sizeof(sessionIdLen)) == X_LINK_ERROR) {
            return false;
        }
        if(sessionIdLen > 0) {
            if(transaction.write(sessionId.data(), sessionIdLen) == X_LINK_ERROR) {
                return false;
            }
        }
        if(!package.empty()) {
            if(transaction.write(package.data(), package.size()) == X_LINK_ERROR) {
                return false;
            }
        }

        // On a cache miss RVC2NG Gate unpacks the firmware before acknowledging the upload.
        if(deviceInfo.platform == X_LINK_RVC2NG) transaction.setTimeout(RVC2NG_UPLOAD_ACK_TIMEOUT_MS);
        if(transaction.readHeader(request, false) == X_LINK_ERROR) {
            lastError = "DeviceGate failed to read the firmware upload acknowledgement";
            return false;
        }
        if(request.RequestNum == RESPONSE_ERROR) {
            lastError = "DeviceGate upload fwp not successful - got no response";
            spdlog::warn(lastError);
            return false;
        }
    }
    transaction.complete();
    sessionCreated = true;
    return true;
}

bool DeviceGate::startSession() {
    // A refused create (the Gate runs another client's session) leaves no session to start; lastError keeps the reason
    if(sessionId.empty()) return false;
    return impl->startSession(sessionId);
}

std::string DeviceGate::getLastError() const {
    return impl ? impl->lastError : std::string{};
}

bool DeviceGate::HTTPImpl::startSession(std::string sessionId) {
    std::string url = fmt::format("{}/{}/start", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Post(url.c_str())) {
        if(res->status != 200) {
            lastError = fmt::format("start session failed - status: {}, error: {}", res->status, trimTrailing(res->body));
            spdlog::warn(lastError);
            return false;
        }
        spdlog::debug("DeviceGate start fwp successful");
        return true;
    } else {
        lastError = "DeviceGate start fwp not successful - got no response";
        spdlog::debug(lastError);
    }

    return false;
}

bool DeviceGate::USBImpl::startSession(std::string sessionId) {
    lastError.clear();
    GateTransaction transaction(deviceInfo.name, timeout, &lastError);
    USBRequest_t request;
    request.RequestNum = START_SESSION;
    request.RequestSize = sessionId.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }
    if(transaction.write(sessionId.c_str(), sessionId.size()) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, false) == X_LINK_ERROR) {
        return false;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        lastError = "DeviceGate start fwp not successful - got no response";
        spdlog::debug(lastError);
        return false;
    }
    transaction.complete();
    spdlog::debug("DeviceGate start fwp successful");
    return true;
}

bool DeviceGate::stopSession() {
    auto sessionState = getState();
    if(sessionState == SessionState::STOPPED || sessionState == SessionState::DESTROYED) {
        spdlog::warn("DeviceGate trying to stop already stopped session");
        return true;
    }

    if(sessionState == SessionState::NOT_CREATED) {
        spdlog::debug("No need to stop a session that wasn't created.");
        return true;
    }
    return impl->stopSession(sessionId);
}

bool DeviceGate::HTTPImpl::stopSession(std::string sessionId) {
    std::string url = fmt::format("{}/{}/stop", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Post(url.c_str())) {
        if(res->status != 200) {
            spdlog::warn("DeviceGate stopSession not successful - status: {}, error: {}", res->status, res->body);
            return false;
        }
        spdlog::debug("DeviceGate stopSession successful");
        return true;
    } else {
        spdlog::error("DeviceGate stopSession not successful - got no response");
    }

    return false;
}

bool DeviceGate::USBImpl::stopSession(std::string sessionId) {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = STOP_SESSION;
    request.RequestSize = sessionId.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }
    if(transaction.write(sessionId.c_str(), sessionId.size()) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, false) == X_LINK_ERROR) {
        return false;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        spdlog::error("DeviceGate stopSession not successful - got no response");
        return false;
    }
    transaction.complete();
    spdlog::debug("DeviceGate stopSession successful");
    return true;
}

bool DeviceGate::destroySession() {
    if(getState() == SessionState::DESTROYED) {
        spdlog::debug("DeviceGate trying to destroy already destroyed session");
        return true;
    }

    if(getState() == SessionState::NOT_CREATED) {
        spdlog::debug("No need to destroy a session that wasn't created.");
        return true;
    }
    return impl->destroySession(sessionId);
}

bool DeviceGate::HTTPImpl::destroySession(std::string sessionId) {
    std::string url = fmt::format("{}/{}/destroy", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Post(url.c_str())) {
        if(res->status != 200) {
            spdlog::warn("DeviceGate destroySession not successful - status: {}, error: {}", res->status, res->body);
            return false;
        }
        spdlog::debug("DeviceGate destroySession successful");
        return true;
    } else {
        spdlog::error("DeviceGate destroySession not successful - got no response");
    }
    return false;
}

bool DeviceGate::USBImpl::destroySession(std::string sessionId) {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = DESTROY_SESSION;
    request.RequestSize = sessionId.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }
    if(transaction.write(sessionId.c_str(), sessionId.size()) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, false) == X_LINK_ERROR) {
        return false;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        spdlog::error("DeviceGate destroySession not successful - got no response");
        return false;
    }
    transaction.complete();
    spdlog::debug("DeviceGate destroySession successful");
    return true;
}

bool DeviceGate::deleteSession() {
    if(getState() == SessionState::NOT_CREATED) {
        spdlog::debug("No need to delete a session that wasn't created.");
        return true;
    }
    return impl->deleteSession(sessionId);
}

bool DeviceGate::HTTPImpl::deleteSession(std::string sessionId) {
    std::string url = fmt::format("{}/{}", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Delete(url.c_str())) {
        if(res->status != 200) {
            spdlog::warn("DeviceGate deleteSession not successful - status: {}, error: {}", res->status, res->body);
            return false;
        }
        spdlog::debug("DeviceGate deleteSession successful");
        return true;
    } else {
        spdlog::error("DeviceGate deleteSession not successful - got no response");
    }
    return false;
}

bool DeviceGate::USBImpl::deleteSession(std::string sessionId) {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = DELETE_SESSION;
    request.RequestSize = sessionId.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return false;
    }
    if(transaction.write(sessionId.c_str(), sessionId.size()) == X_LINK_ERROR) {
        return false;
    }

    if(transaction.readHeader(request, false) == X_LINK_ERROR) {
        return false;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        spdlog::error("DeviceGate deleteSession not successful - got no response");
        return false;
    }
    transaction.complete();
    spdlog::debug("DeviceGate deleteSession successful");
    return true;
}

DeviceGate::SessionState DeviceGate::getState() {
    if(!sessionCreated) {
        spdlog::debug("Session not yet created - can't get the session state from gate");
        return SessionState::NOT_CREATED;
    }
    return impl->getState(sessionId);
}

DeviceGate::SessionState DeviceGate::HTTPImpl::getState(std::string sessionId) {
    auto sessionState = SessionState::CREATED;
    std::string url = fmt::format("{}/{}", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Get(url.c_str())) {
        if(res->status != 200) {
            spdlog::warn("DeviceGate getState not successful - status: {}, error: {}", res->status, res->body);
            return SessionState::ERROR_STATE;
        }
        auto resp = nlohmann::json::parse(res->body);
        spdlog::trace("DeviceGate getState response: {}", resp.dump());

        std::string sessionStateStr = resp["state"];
        if(sessionStateStr == "CREATED") {
            sessionState = SessionState::CREATED;
        } else if(sessionStateStr == "RUNNING") {
            sessionState = SessionState::RUNNING;
        } else if(sessionStateStr == "STOPPED") {
            sessionState = SessionState::STOPPED;
        } else if(sessionStateStr == "STOPPING") {
            sessionState = SessionState::STOPPING;
        } else if(sessionStateStr == "CRASHED") {
            sessionState = SessionState::CRASHED;
        } else if(sessionStateStr == "DESTROYED") {
            sessionState = SessionState::DESTROYED;
        } else {
            spdlog::warn("DeviceGate getState not successful - unknown session state: {}", sessionStateStr);
            sessionState = SessionState::ERROR_STATE;
        }
        return sessionState;
    } else {
        spdlog::warn("DeviceGate getState not successful - got no response");
    }
    return SessionState::ERROR_STATE;
}

DeviceGate::SessionState DeviceGate::USBImpl::getState(std::string sessionId) {
    GateTransaction transaction(deviceInfo.name, timeout);
    auto sessionState = SessionState::CREATED;
    USBRequest_t request;
    request.RequestNum = GET_STATE;
    request.RequestSize = sessionId.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return SessionState::ERROR_STATE;
    }
    if(transaction.write(sessionId.c_str(), sessionId.size()) == X_LINK_ERROR) {
        return SessionState::ERROR_STATE;
    }

    if(transaction.readHeader(request, true) == X_LINK_ERROR) {
        return SessionState::ERROR_STATE;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        spdlog::warn("DeviceGate getState not successful - got no response");
        return SessionState::ERROR_STATE;
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return SessionState::ERROR_STATE;
    }
    auto resp = nlohmann::json::parse(respBuffer);
    spdlog::trace("DeviceGate getState response: {}", resp.dump());

    std::string sessionStateStr = resp["state"];
    if(sessionStateStr == "CREATED") {
        sessionState = SessionState::CREATED;
    } else if(sessionStateStr == "RUNNING") {
        sessionState = SessionState::RUNNING;
    } else if(sessionStateStr == "STOPPED") {
        sessionState = SessionState::STOPPED;
    } else if(sessionStateStr == "STOPPING") {
        sessionState = SessionState::STOPPING;
    } else if(sessionStateStr == "CRASHED") {
        sessionState = SessionState::CRASHED;
    } else if(sessionStateStr == "DESTROYED") {
        sessionState = SessionState::DESTROYED;
    } else {
        spdlog::warn("DeviceGate getState not successful - unknown session state: {}", sessionStateStr);
        sessionState = SessionState::ERROR_STATE;
    }

    transaction.complete();
    return sessionState;
}

std::optional<std::vector<uint8_t>> DeviceGate::getFile(const std::string& fileUrl, std::string& filename) {
    return impl->getFile(fileUrl, filename);
}

std::optional<std::vector<uint8_t>> DeviceGate::HTTPImpl::getFile(const std::string& fileUrl, std::string& filename) {
    // Send a GET request to the server
    if(auto res = pimpl->cli->Get(fileUrl.c_str())) {
        if(res->status == 200) {
            filename = res->get_header_value("X-Filename");
            // Convert the response body to a vector of uint8_t
            std::vector<uint8_t> fileData(res->body.begin(), res->body.end());

            spdlog::debug("File download successful. Filename: {}", filename);
            return fileData;
        } else {
            spdlog::warn("File download not successful - status: {}, error: {}", res->status, res->body);
            return std::nullopt;
        }
    } else {
        spdlog::warn("File download not successful - got no response");
        return std::nullopt;
    }
}

std::optional<std::vector<uint8_t>> DeviceGate::USBImpl::getFile(const std::string& fileUrl, std::string& filename) {
    GateTransaction transaction(deviceInfo.name, timeout);
    USBRequest_t request;
    request.RequestNum = GET_FILE;
    request.RequestSize = fileUrl.size();
    if(transaction.write(&request, sizeof(USBRequest_t)) == X_LINK_ERROR) {
        return std::nullopt;
    }
    if(transaction.write(fileUrl.c_str(), fileUrl.size()) == X_LINK_ERROR) {
        return std::nullopt;
    }

    if(transaction.readHeader(request, true, std::numeric_limits<int>::max()) == X_LINK_ERROR) {
        return std::nullopt;
    }
    if(request.RequestNum == RESPONSE_ERROR) {
        spdlog::warn("File download not successful - got no response");
        return std::nullopt;
    }

    std::vector<uint8_t> respBuffer;
    respBuffer.resize(request.RequestSize);
    if(transaction.read(respBuffer.data(), request.RequestSize) == X_LINK_ERROR) {
        return std::nullopt;
    }
    auto resp = nlohmann::json::parse(respBuffer);

    filename = resp["filename"].get<std::string>();
    std::vector<uint8_t> fileData(resp["data"].get<std::vector<uint8_t>>());

    transaction.complete();
    spdlog::debug("File download successful. Filename: {}", filename);
    return fileData;
}

void DeviceGate::waitForSessionEnd() {
    while(true) {
        switch(this->getState()) {
            case SessionState::CREATED:
            case SessionState::RUNNING:
            case SessionState::STOPPING:
                break;  // Nothing to do, wait for another state change
            case SessionState::ERROR_STATE:
                spdlog::error("DeviceGate session state is in error state - exiting");
                return;  // Session is in error state, we can exit
            case SessionState::STOPPED:
            case SessionState::CRASHED:
            case SessionState::DESTROYED:
            case SessionState::NOT_CREATED:
                return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
}

std::optional<DeviceGate::CrashDump> DeviceGate::getCrashDump() {
    auto currentVersion = getVersion();
    auto requiredVersion = Version(0, 0, 14);
    if(currentVersion < requiredVersion) {
        spdlog::warn("The gate version does not support transfering over the crash dump. Current version {}, required is {}",
                     currentVersion.toString(),
                     requiredVersion.toString());
        return std::nullopt;
    }

    std::string url = fmt::format("{}/{}/core_dump", sessionsEndpoint, sessionId);
    std::string filename;
    auto fileData = DeviceGate::getFile(url, filename);
    if(fileData) {
        return CrashDump{std::move(*fileData), filename};
    }
    spdlog::warn("Could not retrieve file from the device gate");
    return std::nullopt;
}

}  // namespace dai
