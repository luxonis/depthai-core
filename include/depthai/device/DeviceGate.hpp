#pragma once

// std
#include <XLink/XLinkPublicDefines.h>

#include <chrono>
#include <cstdint>
#include <string>
#include <thread>
#include <type_traits>

// project
#include <optional>

#include "depthai/device/Version.hpp"
#include "depthai/utility/Pimpl.hpp"
#include "depthai/xlink/XLinkConnection.hpp"
#include "depthai/xlink/XLinkStream.hpp"
namespace dai {

/**
 * Represents the DepthAI Gate with the methods to interact with it.
 */
class DeviceGate {
   public:
    enum class SessionState { NOT_CREATED, CREATED, RUNNING, STOPPED, STOPPING, CRASHED, DESTROYED, ERROR_STATE };

    struct CrashDump {
        std::vector<uint8_t> data;
        std::string filename;
    };
    /**
     * Connects to DepthAI Gate
     * @param deviceInfo Device to connect to
     */
    DeviceGate(const DeviceInfo& deviceInfo);
    ~DeviceGate();
    bool isOkay();
    /**
     * Creates a firmware session and uploads the firmware if the gate does not have it
     * @param exclusive Whether to protect the session
     * @param watchdogTimeout Keepalive timeout of this host, if it is not the default. 0: this host sends no keepalives
     */
    bool createSession(bool exclusive = true, std::optional<std::chrono::milliseconds> watchdogTimeout = std::nullopt);
    bool startSession();
    bool stopSession();
    bool deleteSession();
    bool destroySession();
    SessionState getState();

    std::string getLastError() const;

    // Waits for the gate session to end
    void waitForSessionEnd();

    std::optional<CrashDump> getCrashDump();

    struct VersionInfo {
        std::string gate, os;
    };
    Version getVersion();
    VersionInfo getAllVersion();

   private:
    class FirmwarePackage;

    class GateImpl {
       public:
        virtual ~GateImpl();
        std::string lastError;
        virtual bool isOkay() = 0;
        virtual bool createSession(std::string version,
                                   bool exclusive,
                                   std::optional<std::chrono::milliseconds> watchdogTimeout,
                                   FirmwarePackage& firmware,
                                   std::string& sessionId,
                                   std::atomic_bool& sessionCreated) = 0;
        virtual bool startSession(std::string sessionId) = 0;
        virtual bool stopSession(std::string sessionId) = 0;
        virtual bool deleteSession(std::string sessionId) = 0;
        virtual bool destroySession(std::string sessionId) = 0;
        virtual SessionState getState(std::string sessionId) = 0;
        virtual Version getVersion() = 0;
        virtual VersionInfo getAllVersion() = 0;
        virtual std::optional<std::vector<uint8_t>> getFile(const std::string& fileUrl, std::string& filename) = 0;
    };

    class USBImpl : public GateImpl {
       public:
        USBImpl(const DeviceInfo& deviceInfo, int timeout);
        ~USBImpl() = default;
        bool isOkay() override;
        bool createSession(std::string version,
                           bool exclusive,
                           std::optional<std::chrono::milliseconds> watchdogTimeout,
                           FirmwarePackage& firmware,
                           std::string& sessionId,
                           std::atomic_bool& sessionCreated) override;
        bool startSession(std::string sessionId) override;
        bool stopSession(std::string sessionId) override;
        bool deleteSession(std::string sessionId) override;
        bool destroySession(std::string sessionId) override;
        SessionState getState(std::string sessionId) override;
        Version getVersion() override;
        VersionInfo getAllVersion() override;
        std::optional<std::vector<uint8_t>> getFile(const std::string& fileUrl, std::string& filename) override;

       private:
        DeviceInfo deviceInfo;
        int timeout;
    };

    class HTTPImpl : public GateImpl {
       public:
        HTTPImpl(DeviceInfo deviceInfo);
        ~HTTPImpl() = default;
        bool isOkay() override;
        bool createSession(std::string version,
                           bool exclusive,
                           std::optional<std::chrono::milliseconds> watchdogTimeout,
                           FirmwarePackage& firmware,
                           std::string& sessionId,
                           std::atomic_bool& sessionCreated) override;
        bool startSession(std::string sessionId) override;
        bool stopSession(std::string sessionId) override;
        bool deleteSession(std::string sessionId) override;
        bool destroySession(std::string sessionId) override;
        SessionState getState(std::string sessionId) override;
        Version getVersion() override;
        VersionInfo getAllVersion() override;
        std::optional<std::vector<uint8_t>> getFile(const std::string& fileUrl, std::string& filename) override;

       private:
        // pimpl
        class Impl;
        Pimpl<Impl> pimpl;
    };

    std::shared_ptr<GateImpl> impl;

    DeviceInfo deviceInfo;

    std::thread stateMonitoringThread;

    std::optional<std::vector<uint8_t>> getFile(const std::string& fileUrl, std::string& filename);

    // state of the session
    std::atomic_bool sessionCreated{false};

    XLinkPlatform_t platform;
    std::shared_ptr<XLinkConnection> gateConnection;
    std::shared_ptr<XLinkStream> gateStream;
    std::string version;

    std::string sessionId;
};

}  // namespace dai
