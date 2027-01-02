#include "device/DeviceGate.hpp"

#include <XLink/XLink.h>
#include <XLink/XLinkPublicDefines.h>

#include <algorithm>
#include <exception>
#include <fstream>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "build/version.hpp"
#include "device/Device.hpp"
#include "httplib.h"
#include "nlohmann/json.hpp"
#include "spdlog/fmt/fmt.h"
#include "utility/Environment.hpp"
#include "utility/Logging.hpp"
#include "utility/PimplImpl.hpp"
#include "utility/Platform.hpp"
#include "utility/Resources.hpp"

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
const int gateFileTimeout = 60000;  // The gate compresses the crash dump before it answers GET_FILE; an unread response blocks the next requests
const auto gateSessionEndTimeout = std::chrono::seconds(30);  // Lets the gate stop an unresponsive firmware; without a limit close() hangs
constexpr size_t maxDownloadSize = size_t{1024} * 1024 * 1024;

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

static void* resizeResponse(void* userData, uint32_t size) noexcept {
    auto* response = static_cast<std::vector<uint8_t>*>(userData);
    try {
        response->assign(static_cast<size_t>(size) + 1, 0);
    } catch(const std::exception&) {
        return nullptr;
    }
    return response->data();
}

static bool gateExchange(const DeviceInfo& deviceInfo,
                         USBRequestID_t requestId,
                         const std::vector<XLinkGateRequestPart_t>& requestParts,
                         int timeout,
                         int responseTimeout,
                         uint32_t& responseId,
                         std::vector<uint8_t>& response) {
    responseId = RESPONSE_ERROR;
    return XLinkGateExchange(deviceInfo.name.c_str(),
                             requestId,
                             requestParts.data(),
                             static_cast<int>(requestParts.size()),
                             &responseId,
                             resizeResponse,
                             &response,
                             timeout,
                             responseTimeout)
           == X_LINK_SUCCESS;
}

class DeviceGate::HTTPImpl::Impl {
   public:
    Impl() = default;

    std::unique_ptr<httplib::Client> cli;
};
DeviceGate::~DeviceGate() {}

DeviceGate::DeviceGate(const DeviceInfo& deviceInfo) : deviceInfo(deviceInfo) {
    if((deviceInfo.state != X_LINK_GATE) && (deviceInfo.state != X_LINK_GATE_SETUP)) {
        throw std::invalid_argument(
            "Device is already used by another application/process. Make sure to close all applications/processes using the device before starting a new one.");
    }
    if(deviceInfo.platform != X_LINK_RVC3 && deviceInfo.platform != X_LINK_RVC4) {
        throw std::invalid_argument("Gate only supports RVC3 and RVC4 platforms");
    }
    this->platform = deviceInfo.platform;
    if(deviceInfo.platform == X_LINK_RVC3) {
        version = DEPTHAI_DEVICE_RVC3_VERSION;
    } else if(deviceInfo.platform == X_LINK_RVC4) {
        version = DEPTHAI_DEVICE_RVC4_VERSION;
    } else {
        throw std::runtime_error("Unknown platform");
    }

    if(deviceInfo.protocol == X_LINK_USB_EP) {
        impl = std::make_shared<USBImpl>(deviceInfo, gateTimeout);
    } else {
        impl = std::make_shared<HTTPImpl>(deviceInfo);
    }
}

DeviceGate::HTTPImpl::HTTPImpl(DeviceInfo deviceInfo) {
    pimpl->cli = std::make_unique<httplib::Client>(deviceInfo.name, DEFAULT_PORT);
    pimpl->cli->set_read_timeout(60);  // 60 seconds timeout to allow for compressing the crash dumps without async
    pimpl->cli->set_payload_max_length(maxDownloadSize);
#ifdef SO_NOSIGPIPE
    pimpl->cli->set_socket_options([](socket_t sock) {  // cpp-httplib sends with flags 0: on macOS a send on a reset connection raises SIGPIPE
        int enable = 1;
        setsockopt(sock, SOL_SOCKET, SO_NOSIGPIPE, &enable, sizeof(enable));
    });
#endif
}

DeviceGate::USBImpl::USBImpl(const DeviceInfo& deviceInfo, int timeout) : deviceInfo(deviceInfo), timeout(timeout) {}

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
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, GET_VERSION, {}, timeout, timeout, responseId, respBuffer) || responseId == RESPONSE_ERROR) {
        return {0, 0, 0};
    }

    auto result = nlohmann::json::parse(respBuffer)["version_gate"].get<std::string>();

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
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, GET_VERSION, {}, timeout, timeout, responseId, respBuffer) || responseId == RESPONSE_ERROR) {
        return {};
    }
    auto result = nlohmann::json::parse(respBuffer);

    VersionInfo info;
    info.gate = result.value("version_gate", "");
    info.os = result.value("version_os", "");
    return info;
}

bool DeviceGate::createSession(bool exclusive) {
    return impl->createSession(version, exclusive, platform, sessionId, sessionCreated);
}

bool DeviceGate::HTTPImpl::createSession(
    std::string version, bool exclusive, XLinkPlatform_t platform, std::string& sessionId, std::atomic_bool& sessionCreated) {
    lastError.clear();

    nlohmann::json createSessionBody = {
        {"name", "depthai_session"}, {"fwp_version", version}, {"library_version", build::VERSION}, {"protected", exclusive}, {"stop_qmmf_server", true}};

    logger::debug("DeviceGate createSession: {}", createSessionBody.dump());

    if(auto res = pimpl->cli->Post(sessionsEndpoint.c_str(), createSessionBody.dump(), "application/json")) {
        if(res->status != 200) {
            lastError = fmt::format("DeviceGate createSession not successful - status: {}, error: {}", res->status, trimTrailing(res->body));
            logger::warn(lastError);
            return false;
        }
        auto resp = nlohmann::json::parse(res->body);
        logger::debug("DeviceGate createSession response: {}", resp.dump());

        sessionId = resp["id"];
        bool fwpExists = resp["fwp_exists"].get<bool>();

        if(!fwpExists) {
            std::vector<uint8_t> package;
            std::string path;
            if(!path.empty()) {
                std::ifstream fwStream(path, std::ios::binary);
                if(!fwStream.is_open()) throw std::runtime_error(fmt::format("Cannot flash bootloader, binary at path: {} doesn't exist", path));
                package = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(fwStream), {});
            } else {
                package = platform == X_LINK_RVC3 ? Resources::getInstance().getDeviceRVC3Fwp() : Resources::getInstance().getDeviceRVC4Fwp();
            }

            // TODO(themarpe) - Inefficient
            httplib::UploadFormDataItems items = {
                {"file", std::string(package.begin(), package.end()), "depthai-device-kb-fwp.tar.xz", "application/octet-stream"},
            };

            std::string url = fmt::format("{}/{}/fwp", sessionsEndpoint, sessionId);
            if(auto res = pimpl->cli->Post(url.c_str(), items)) {
                if(res.value().status == 200) {
                    logger::debug("DeviceGate upload fwp successful");
                    sessionCreated = true;
                    return true;
                } else {
                    lastError = fmt::format("DeviceGate upload fwp not successful - status: {}, error: {}", res.value().status, trimTrailing(res.value().body));
                    logger::warn(lastError);
                    return false;
                }

            } else {
                lastError = "DeviceGate upload fwp not successful - got no response";
                logger::warn(lastError);
                return false;
            }
        }
        sessionCreated = true;
        return true;
    } else {
        lastError = "DeviceGate createSession not successful - got no response";
        logger::warn(lastError);
    }
    return false;
}

bool DeviceGate::USBImpl::createSession(
    std::string version, bool exclusive, XLinkPlatform_t platform, std::string& sessionId, std::atomic_bool& sessionCreated) {
    lastError.clear();

    nlohmann::json createSessionBody = {{"name", "depthai_session"}, {"fwp_version", version}, {"library_version", build::VERSION}, {"protected", exclusive}};

    auto createSessionBodyStr = createSessionBody.dump();
    logger::debug("DeviceGate createSession: {}", createSessionBodyStr);
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo,
                     CREATE_SESSION,
                     {{createSessionBodyStr.data(), static_cast<uint32_t>(createSessionBodyStr.size())}},
                     timeout,
                     timeout,
                     responseId,
                     respBuffer)) {
        return false;
    }
    if(responseId == RESPONSE_ERROR) {
        lastError = "DeviceGate createSession not successful - got no response";
        logger::warn(lastError);
        return false;
    }
    auto resp = nlohmann::json::parse(respBuffer);
    logger::debug("DeviceGate createSession response: {}", resp.dump());

    sessionId = resp["id"];
    bool fwpExists = resp["fwp_exists"].get<bool>();

    if(!fwpExists) {
        std::vector<uint8_t> package;
        std::string path;
        if(!path.empty()) {
            std::ifstream fwStream(path, std::ios::binary);
            if(!fwStream.is_open()) throw std::runtime_error(fmt::format("Cannot flash bootloader, binary at path: {} doesn't exist", path));
            package = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(fwStream), {});
        } else {
            package = platform == X_LINK_RVC3 ? Resources::getInstance().getDeviceRVC3Fwp() : Resources::getInstance().getDeviceRVC4Fwp();
        }

        const auto sessionIdLen = static_cast<uint32_t>(sessionId.size());
        const auto packageSize = static_cast<uint64_t>(package.size());
        const auto payloadSize = static_cast<uint64_t>(sizeof(uint32_t)) + sessionIdLen + packageSize;
        if(payloadSize > std::numeric_limits<uint32_t>::max()) {
            lastError = fmt::format("DeviceGate upload fwp payload too large: {}", payloadSize);
            logger::error(lastError);
            return false;
        }

        const std::vector<XLinkGateRequestPart_t> uploadParts = {
            {&sessionIdLen, sizeof(sessionIdLen)}, {sessionId.data(), sessionIdLen}, {package.data(), static_cast<uint32_t>(package.size())}};
        if(!gateExchange(deviceInfo, UPLOAD_FWP, uploadParts, timeout, timeout, responseId, respBuffer)) {
            return false;
        }
        if(responseId == RESPONSE_ERROR) {
            lastError = "DeviceGate upload fwp not successful - got no response";
            logger::warn(lastError);
            return false;
        }
    }
    sessionCreated = true;
    return true;
}

bool DeviceGate::startSession() {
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
            logger::warn(lastError);
            return false;
        }
        logger::debug("DeviceGate start fwp successful");
        return true;
    } else {
        lastError = "DeviceGate start fwp not successful - got no response";
        logger::debug(lastError);
    }

    return false;
}

bool DeviceGate::USBImpl::startSession(std::string sessionId) {
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, START_SESSION, {{sessionId.data(), static_cast<uint32_t>(sessionId.size())}}, timeout, timeout, responseId, respBuffer)) {
        return false;
    }
    if(responseId == RESPONSE_ERROR) {
        lastError = "DeviceGate start fwp not successful - got no response";
        logger::debug(lastError);
        return false;
    }
    logger::debug("DeviceGate start fwp successful");
    return true;
}

bool DeviceGate::destroySession() {
    if(getState() == SessionState::DESTROYED) {
        logger::debug("DeviceGate trying to destroy already destroyed session");
        return true;
    }

    if(getState() == SessionState::NOT_CREATED) {
        logger::debug("No need to destroy a session that wasn't created.");
        return true;
    }
    return impl->destroySession(sessionId);
}

bool DeviceGate::HTTPImpl::destroySession(std::string sessionId) {
    std::string url = fmt::format("{}/{}/destroy", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Post(url.c_str())) {
        if(res->status != 200) {
            logger::warn("DeviceGate destroySession not successful - status: {}, error: {}", res->status, res->body);
            return false;
        }
        logger::debug("DeviceGate destroySession successful");
        return true;
    } else {
        logger::error("DeviceGate destroySession not successful - got no response");
    }
    return false;
}

bool DeviceGate::USBImpl::destroySession(std::string sessionId) {
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, DESTROY_SESSION, {{sessionId.data(), static_cast<uint32_t>(sessionId.size())}}, timeout, timeout, responseId, respBuffer)) {
        return false;
    }
    if(responseId == RESPONSE_ERROR) {
        logger::error("DeviceGate destroySession not successful - got no response");
        return false;
    }
    logger::debug("DeviceGate destroySession successful");
    return true;
}

DeviceGate::SessionState DeviceGate::getState() {
    if(!sessionCreated) {
        logger::debug("Session not yet created - can't get the session state from gate");
        return SessionState::NOT_CREATED;
    }
    return impl->getState(sessionId);
}

DeviceGate::SessionState DeviceGate::HTTPImpl::getState(std::string sessionId) {
    auto sessionState = SessionState::CREATED;
    std::string url = fmt::format("{}/{}", sessionsEndpoint, sessionId);
    if(auto res = pimpl->cli->Get(url.c_str())) {
        if(res->status != 200) {
            logger::warn("DeviceGate getState not successful - status: {}, error: {}", res->status, res->body);
            return SessionState::ERROR_STATE;
        }
        auto resp = nlohmann::json::parse(res->body);
        logger::trace("DeviceGate getState response: {}", resp.dump());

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
            logger::warn("DeviceGate getState not successful - unknown session state: {}", sessionStateStr);
            sessionState = SessionState::ERROR_STATE;
        }
        return sessionState;
    } else {
        logger::warn("DeviceGate getState not successful - got no response");
    }
    return SessionState::ERROR_STATE;
}

DeviceGate::SessionState DeviceGate::USBImpl::getState(std::string sessionId) {
    auto sessionState = SessionState::CREATED;
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, GET_STATE, {{sessionId.data(), static_cast<uint32_t>(sessionId.size())}}, timeout, timeout, responseId, respBuffer)) {
        return SessionState::ERROR_STATE;
    }
    if(responseId == RESPONSE_ERROR) {
        logger::warn("DeviceGate getState not successful - got no response");
        return SessionState::ERROR_STATE;
    }
    auto resp = nlohmann::json::parse(respBuffer);
    logger::trace("DeviceGate getState response: {}", resp.dump());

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
        logger::warn("DeviceGate getState not successful - unknown session state: {}", sessionStateStr);
        sessionState = SessionState::ERROR_STATE;
    }

    return sessionState;
}

std::optional<std::vector<uint8_t>> DeviceGate::getFile(const std::string& fileUrl, std::string& filename) {
    return impl->getFile(fileUrl, filename);
}

std::optional<std::vector<uint8_t>> DeviceGate::HTTPImpl::getFile(const std::string& fileUrl, std::string& filename) {
    constexpr size_t maxErrorBodySize = 4096;
    std::vector<uint8_t> fileData;
    std::string errorBody;
    bool isSuccess = false;
    auto res = pimpl->cli->Get(
        fileUrl,
        [&](const httplib::Response& response) {
            fileData.clear();
            errorBody.clear();
            isSuccess = (response.status == 200);
            if(isSuccess) {
                const size_t contentLength = response.get_header_value_u64("Content-Length");
                if(contentLength > 0 && contentLength <= maxDownloadSize) {
                    fileData.reserve(contentLength);
                }
            }
            return true;
        },
        [&](const char* data, size_t dataLength) {
            if(isSuccess) {
                const auto* bytes = reinterpret_cast<const uint8_t*>(data);
                fileData.insert(fileData.end(), bytes, bytes + dataLength);
            } else if(errorBody.size() < maxErrorBodySize) {
                errorBody.append(data, std::min(dataLength, maxErrorBodySize - errorBody.size()));
            }
            return true;
        });
    if(res) {
        if(res->status == 200) {
            filename = res->get_header_value("X-Filename");
            logger::debug("File download successful. Filename: {}", filename);
            return fileData;
        }
        logger::warn("File download not successful - status: {}, error: {}", res->status, errorBody);
        return std::nullopt;
    }
    logger::warn("File download not successful - got no response");
    return std::nullopt;
}

std::optional<std::vector<uint8_t>> DeviceGate::USBImpl::getFile(const std::string& fileUrl, std::string& filename) {
    uint32_t responseId = RESPONSE_ERROR;
    std::vector<uint8_t> respBuffer;
    if(!gateExchange(deviceInfo, GET_FILE, {{fileUrl.data(), static_cast<uint32_t>(fileUrl.size())}}, timeout, gateFileTimeout, responseId, respBuffer)) {
        logger::warn("File download not successful - the USB gate exchange failed");
        return std::nullopt;
    }
    if(responseId == RESPONSE_ERROR) {
        logger::warn("File download not successful - got no response");
        return std::nullopt;
    }
    auto resp = nlohmann::json::parse(respBuffer);

    filename = resp["filename"].get<std::string>();
    std::vector<uint8_t> fileData(resp["data"].get<std::vector<uint8_t>>());

    logger::debug("File download successful. Filename: {}", filename);
    return fileData;
}

void DeviceGate::waitForSessionEnd() {
    const auto deadline = std::chrono::steady_clock::now() + gateSessionEndTimeout;
    while(true) {
        switch(this->getState()) {
            case SessionState::NOT_CREATED:
            case SessionState::CREATED:
            case SessionState::RUNNING:
            case SessionState::STOPPING:
                break;
            case SessionState::ERROR_STATE:
                logger::error("DeviceGate session state is in error state - exiting");
                return;
            case SessionState::STOPPED:
            case SessionState::CRASHED:
            case SessionState::DESTROYED:
                return;
        }
        if(std::chrono::steady_clock::now() >= deadline) {
            logger::warn("DeviceGate session did not end within {} s - continuing", gateSessionEndTimeout.count());
            return;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1000));
    }
}

std::optional<DeviceGate::CrashDump> DeviceGate::getCrashDump() {
    auto currentVersion = getVersion();
    auto requiredVersion = Version(0, 0, 14);
    if(currentVersion < requiredVersion) {
        logger::warn("The gate version does not support transfering over the crash dump. Current version {}, required is {}",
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
    logger::warn("Could not retrieve file from the device gate");
    return std::nullopt;
}

}  // namespace dai
