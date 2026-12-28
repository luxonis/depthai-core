#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "depthai/depthai.hpp"
#include "utility/Environment.hpp"

namespace {

using namespace std::chrono_literals;
namespace fs = std::filesystem;

constexpr auto NO_CALLBACK_TIMEOUT = 5s;
constexpr auto CRASH_DUMP_CALLBACK_TIMEOUT = 60s;
constexpr auto CRASH_DUMP_FILE_TIMEOUT = 15s;
constexpr auto PIPELINE_RUNNING_TIMEOUT = 15s;
constexpr auto RECONNECT_EVENT_TIMEOUT = 45s;
constexpr auto CRASH_DETECTION_TIMEOUT = 60s;
constexpr auto DEVICE_REBOOT_TIMEOUT = 60s;

class ScopedEnvVar {
   public:
    ScopedEnvVar(std::string key, std::optional<std::string> value) : key(std::move(key)) {
        if(const char* existing = std::getenv(this->key.c_str())) {
            previous = std::string(existing);
        }

        if(value.has_value()) {
            dai::utility::setEnv(this->key, *value);
        } else {
            dai::utility::unsetEnv(this->key);
        }
    }

    ~ScopedEnvVar() {
        if(previous.has_value()) {
            dai::utility::setEnv(key, *previous);
        } else {
            dai::utility::unsetEnv(key);
        }
    }

   private:
    std::string key;
    std::optional<std::string> previous;
};

struct CrashObserver {
    std::mutex mtx;
    std::condition_variable cv;
    std::vector<std::shared_ptr<dai::CrashDump>> dumps;

    void callback(const std::shared_ptr<dai::CrashDump>& dump) {
        std::lock_guard<std::mutex> lock(mtx);
        dumps.push_back(dump);
        cv.notify_all();
    }

    bool waitForCount(size_t expectedCount, std::chrono::milliseconds timeout) {
        std::unique_lock<std::mutex> lock(mtx);
        return cv.wait_for(lock, timeout, [&] { return dumps.size() >= expectedCount; });
    }

    size_t count() {
        std::lock_guard<std::mutex> lock(mtx);
        return dumps.size();
    }

    std::shared_ptr<dai::CrashDump> get(size_t index) {
        std::lock_guard<std::mutex> lock(mtx);
        return dumps.at(index);
    }
};

bool waitUntil(const std::function<bool()>& predicate, std::chrono::milliseconds timeout, std::chrono::milliseconds poll = 200ms) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(std::chrono::steady_clock::now() < deadline) {
        if(predicate()) return true;
        std::this_thread::sleep_for(poll);
    }
    return predicate();
}

bool filenameMatchesCrashDumpPattern(const std::string& filename) {
    static const std::string prefix = "crash_dump_";
    static const std::string suffix = ".tar.gz";
    return filename.size() >= prefix.size() + suffix.size() && filename.compare(0, prefix.size(), prefix) == 0
           && filename.compare(filename.size() - suffix.size(), suffix.size(), suffix) == 0;
}

bool isUsbProtocol(XLinkProtocol_t protocol) {
    return protocol == X_LINK_USB_VSC || protocol == X_LINK_USB_CDC || protocol == X_LINK_USB_EP;
}

// RVC4 OS 1.45.0 and older do not send a crash dump of 16 MiB or more completely over USB, and the
// crash dump of crashDevice() is larger, so the host gets no payload. Raise the limit if a newer OS
// still has this problem; the OS versions above the limit must send the full crash dump.
bool sendsIncompleteCrashDumpOverUsb(dai::DeviceBase& device) {
    return device.getPlatform() == dai::Platform::RVC4 && isUsbProtocol(device.getDeviceInfo().protocol)
           && dai::Version(device.getOSVersion()) <= dai::Version(1, 45, 0);
}

void skipPayloadCaseIfIncompleteOverUsb(dai::DeviceBase& device) {
    if(sendsIncompleteCrashDumpOverUsb(device)) {
        SKIP("RVC4 OS 1.45.0 and older cannot send the full crash dump over USB");
    }
}

void requireCrashDumpPayload(const std::shared_ptr<dai::CrashDump>& dump) {
    REQUIRE(dump != nullptr);
    REQUIRE_FALSE(dump->deviceId.empty());
    REQUIRE_FALSE(dump->crashdumpTimestamp.empty());
    REQUIRE_FALSE(dump->depthaiCommitHash.empty());
    if(auto rvc2Dump = std::dynamic_pointer_cast<dai::CrashDumpRVC2>(dump)) {
        REQUIRE_FALSE(rvc2Dump->crashReports.crashReports.empty());
    } else if(auto rvc4Dump = std::dynamic_pointer_cast<dai::CrashDumpRVC4>(dump)) {
        REQUIRE_FALSE(rvc4Dump->data.empty());
        REQUIRE_FALSE(rvc4Dump->filename.empty());
    } else {
        FAIL("Unknown crash dump type returned by callback");
    }
}

void waitForCrashDetection(dai::DeviceBase& device, std::chrono::milliseconds timeout = CRASH_DETECTION_TIMEOUT) {
    bool crashDetected = waitUntil([&] { return device.hasCrashed(); }, timeout);
    REQUIRE(crashDetected);
}

fs::path makeCrashDumpDir() {
    auto base = fs::temp_directory_path() / fs::path("depthai_crashdump_test_" + std::to_string(std::rand()));
    fs::create_directories(base);
    return base;
}

std::optional<std::string> reconnectTimeoutValue(bool disableReconnect) {
    if(disableReconnect) return "0";
    return std::nullopt;
}

void waitForNoCallback(CrashObserver& observer, std::chrono::milliseconds timeout = NO_CALLBACK_TIMEOUT) {
    REQUIRE_FALSE(observer.waitForCount(1, timeout));
}

void waitForPipelineRunning(dai::DeviceBase& device, std::chrono::milliseconds timeout = PIPELINE_RUNNING_TIMEOUT) {
    const bool pipelineRunning = waitUntil(
        [&] {
            try {
                return device.isPipelineRunning();
            } catch(const std::exception&) {
                return false;
            }
        },
        timeout);
    REQUIRE(pipelineRunning);
}

}  // namespace

// Verifies the registration contract: if automatic crashdump collection is disabled
// up front, the callback API should reject registration instead of failing later.
TEST_CASE("Crashdump callback rejects disabled automatic collection") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", std::nullopt);

    SECTION("DEPTHAI_CRASHDUMP=0") {
        ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", "0");
        ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

        dai::Device device;
        REQUIRE_THROWS(device.registerCrashdumpCallback([](std::shared_ptr<dai::CrashDump>) {}));
    }

    SECTION("DEPTHAI_CRASHDUMP_TIMEOUT=0") {
        ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
        ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", "0");

        dai::Device device;
        REQUIRE_THROWS(device.registerCrashdumpCallback([](std::shared_ptr<dai::CrashDump>) {}));
    }
}

// Verifies that automatic collection is controlled dynamically by the env vars:
// a callback registered while enabled must stop firing once collection is disabled.
TEST_CASE("Crashdump callback is not invoked after automatic collection is disabled") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");

    SECTION("DEPTHAI_RECONNECT_TIMEOUT=0") {
        ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", reconnectTimeoutValue(true));
        ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
        ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

        CrashObserver observer;
        std::optional<ScopedEnvVar> disableCrashdump;
        {
            dai::Device device;
            device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

            disableCrashdump.emplace("DEPTHAI_CRASHDUMP", "0");
            device.crashDevice();
            waitForNoCallback(observer);
        }
    }

    SECTION("DEPTHAI_RECONNECT_TIMEOUT unset") {
        ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", reconnectTimeoutValue(false));
        ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
        ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

        CrashObserver observer;
        std::optional<ScopedEnvVar> disableCrashdumpTimeout;
        {
            dai::Device device;
            device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

            disableCrashdumpTimeout.emplace("DEPTHAI_CRASHDUMP_TIMEOUT", "0");
            device.crashDevice();
            waitForNoCallback(observer);
        }
    }
}

// Verifies the basic happy path for automatic collection: a device crash produces
// a callback with a real payload, both with reconnect disabled and with default reconnect behavior.
TEST_CASE("Crashdump callback is invoked on device crash regardless of reconnect timeout setting") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

    SECTION("DEPTHAI_RECONNECT_TIMEOUT=0") {
        ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", reconnectTimeoutValue(true));

        CrashObserver observer;
        dai::Device device;
        skipPayloadCaseIfIncompleteOverUsb(device);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

        device.crashDevice();
        REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
        requireCrashDumpPayload(observer.get(0));
    }

    SECTION("DEPTHAI_RECONNECT_TIMEOUT unset") {
        ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", reconnectTimeoutValue(false));

        CrashObserver observer;
        dai::Device device;
        skipPayloadCaseIfIncompleteOverUsb(device);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

        device.crashDevice();
        REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
        requireCrashDumpPayload(observer.get(0));
    }
}

TEST_CASE("Crashdump callback is invoked when reconnection gives up before the device reboots") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "1");

    CrashObserver observer;
    dai::Device device;
    skipPayloadCaseIfIncompleteOverUsb(device);
    device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

    device.crashDevice();
    REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
    requireCrashDumpPayload(observer.get(0));
}

TEST_CASE("Device that the crashdump callback closes is destroyed without terminate") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "0");

    CrashObserver observer;
    {
        dai::Device device;
        skipPayloadCaseIfIncompleteOverUsb(device);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) {
            device.close();
            observer.callback(dump);
        });

        device.crashDevice();
        REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
        REQUIRE(device.isClosed());
    }
    REQUIRE(observer.count() == 1);
}

TEST_CASE("Crashdump callback is delivered once when processing fails") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "0");
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", "30000");
    const auto crashDumpDir = makeCrashDumpDir();
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", crashDumpDir.string());
    bool throwFromCallback = false;
    SECTION("callback throws") {
        throwFromCallback = true;
    }
    SECTION("archive creation throws") {
        throwFromCallback = false;
    }

    CrashObserver observer;
    {
        dai::Device device;
        skipPayloadCaseIfIncompleteOverUsb(device);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) {
            if(!throwFromCallback) {
                // Invalid UTF-8 makes extra.json serialization throw during archive creation.
                (*dump)["invalidUtf8"] = std::string(1, static_cast<char>(0xff));
            }
            observer.callback(dump);
            if(throwFromCallback) throw std::runtime_error("Injected crashdump callback failure");
        });

        device.crashDevice();
        REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
        requireCrashDumpPayload(observer.get(0));
        REQUIRE_FALSE(observer.waitForCount(2, NO_CALLBACK_TIMEOUT));
        // Closing joins collection and also exercises the shutdown fallback.
        device.close();
        REQUIRE(observer.count() == 1);
    }
    fs::remove_all(crashDumpDir);
}

TEST_CASE("Crashdump callback that throws when close collects the crash dump does not escape close") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);

    CrashObserver observer;
    {
        dai::Device device;
        if(device.getPlatform() != dai::Platform::RVC2) {
            SKIP("Only RVC2 collects the crash dump of a rebooted device in close()");
        }
        const auto deviceId = device.getDeviceId();
        device.setMaxReconnectionAttempts(0);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) {
            observer.callback(dump);
            throw std::runtime_error("Injected crashdump callback failure");
        });

        device.crashDevice();
        REQUIRE(waitUntil(
            [&] {
                const auto [found, info] = dai::XLinkConnection::getDeviceById(deviceId, X_LINK_ANY_STATE, false);
                return found && (info.state == X_LINK_UNBOOTED || info.state == X_LINK_BOOTLOADER);
            },
            DEVICE_REBOOT_TIMEOUT));
        REQUIRE(observer.count() == 0);
        REQUIRE_NOTHROW(device.close());
    }
    REQUIRE(observer.count() == 1);
}

// Verifies the file-output path of automatic collection: when DEPTHAI_CRASHDUMP points
// to a directory, the collected archive is saved there and can be loaded back successfully.
TEST_CASE("Crashdump is written to the configured path") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "0");
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

    auto crashDumpDir = makeCrashDumpDir();
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", crashDumpDir.string());

    CrashObserver observer;
    {
        dai::Device device;
        skipPayloadCaseIfIncompleteOverUsb(device);
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

        device.crashDevice();
        REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
        requireCrashDumpPayload(observer.get(0));

        // The callback runs before the archive is written. Closing joins the
        // collection thread, so a visible filename cannot still be incomplete.
        device.close();

        fs::path expectedPath;
        REQUIRE(waitUntil(
            [&] {
                for(const auto& entry : fs::directory_iterator(crashDumpDir)) {
                    if(!entry.is_regular_file()) continue;
                    const auto filename = entry.path().filename().string();
                    if(filenameMatchesCrashDumpPattern(filename)) {
                        expectedPath = entry.path();
                        return true;
                    }
                }
                return false;
            },
            CRASH_DUMP_FILE_TIMEOUT));

        auto loadedDump = dai::CrashDump::load(expectedPath);
        requireCrashDumpPayload(std::shared_ptr<dai::CrashDump>(std::move(loadedDump)));
    }

    fs::remove_all(crashDumpDir);
}

// Verifies that crashdump collection is not a one-shot state: after a crash, reconnect,
// and pipeline recovery, a later crash should still produce another crashdump callback.
TEST_CASE("Crashdump can be collected more than once when reconnection is allowed") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "45000");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", "30000");

    CrashObserver observer;
    std::mutex reconnectMtx;
    std::condition_variable reconnectCv;
    int reconnectCount = 0;

    auto device = std::make_shared<dai::Device>();
    skipPayloadCaseIfIncompleteOverUsb(*device);
    device->setMaxReconnectionAttempts(5, [&](dai::DeviceBase::ReconnectionStatus status) {
        if(status == dai::DeviceBase::ReconnectionStatus::RECONNECTED) {
            std::lock_guard<std::mutex> lock(reconnectMtx);
            reconnectCount++;
            reconnectCv.notify_all();
        }
    });
    device->registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

    dai::Pipeline pipeline(device);
    auto camera = pipeline.create<dai::node::Camera>()->build();
    auto* cameraOutput = camera->requestOutput(std::make_pair(640, 400));
    REQUIRE(cameraOutput != nullptr);
    auto outputQueue = cameraOutput->createOutputQueue();

    pipeline.start();

    bool hasTimedOut = false;
    auto img = outputQueue->get<dai::ImgFrame>(std::chrono::duration<double>(15), hasTimedOut);
    REQUIRE(!hasTimedOut);
    REQUIRE(img != nullptr);

    device->crashDevice();
    REQUIRE(observer.waitForCount(1, CRASH_DUMP_CALLBACK_TIMEOUT));
    requireCrashDumpPayload(observer.get(0));

    {
        std::unique_lock<std::mutex> lock(reconnectMtx);
        REQUIRE(reconnectCv.wait_for(lock, RECONNECT_EVENT_TIMEOUT, [&] { return reconnectCount >= 1; }));
    }

    waitForPipelineRunning(*device, PIPELINE_RUNNING_TIMEOUT);
    std::optional<ScopedEnvVar> disableReconnectAfterSecondProof;
    if(device->getPlatform() == dai::Platform::RVC4) {
        disableReconnectAfterSecondProof.emplace("DEPTHAI_RECONNECT_TIMEOUT", "0");
    }
    device->crashDevice();
    REQUIRE(observer.waitForCount(2, CRASH_DUMP_CALLBACK_TIMEOUT));
    requireCrashDumpPayload(observer.get(1));

    if(device->getPlatform() != dai::Platform::RVC4) {
        std::unique_lock<std::mutex> lock(reconnectMtx);
        REQUIRE(reconnectCv.wait_for(lock, RECONNECT_EVENT_TIMEOUT, [&] { return reconnectCount >= 2; }));
        lock.unlock();
        waitForPipelineRunning(*device, PIPELINE_RUNNING_TIMEOUT);
    }

    outputQueue->close();
    pipeline.stop();
    device->close();
}

// Verifies the lightweight crash-state surface separately from callback delivery:
// after a crash, the host-side hasCrashed() flag should eventually become true.
TEST_CASE("hasCrashed returns true after device crash") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "0");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", "30000");

    dai::Device device;
    REQUIRE_FALSE(device.hasCrashed());

    device.crashDevice();
    waitForCrashDetection(device, CRASH_DETECTION_TIMEOUT);
    REQUIRE(device.hasCrashed());
    device.close();
}

// Verifies the crash path where the device cannot send the full crash dump (RVC4 OS 1.45.0 and older
// over USB): the crash is detected, no callback is invoked, and the device can be opened again.
// A crash dump download that stops in the middle must not leave the USB link to the device blocked.
TEST_CASE("Incomplete crashdump over USB invokes no callback and keeps the device usable") {
    ScopedEnvVar disableUpload("DEPTHAI_DISABLE_CRASHDUMP_COLLECTION", "1");
    ScopedEnvVar crashDevice("DEPTHAI_CRASH_DEVICE", "1");
    ScopedEnvVar reconnectTimeout("DEPTHAI_RECONNECT_TIMEOUT", "0");
    ScopedEnvVar crashdumpPath("DEPTHAI_CRASHDUMP", std::nullopt);
    ScopedEnvVar crashdumpTimeout("DEPTHAI_CRASHDUMP_TIMEOUT", std::nullopt);

    CrashObserver observer;
    {
        dai::Device device;
        if(!sendsIncompleteCrashDumpOverUsb(device)) {
            SKIP("Only for devices that cannot send the full crash dump (RVC4 OS 1.45.0 and older over USB)");
        }
        device.registerCrashdumpCallback([&](std::shared_ptr<dai::CrashDump> dump) { observer.callback(dump); });

        device.crashDevice();
        waitForCrashDetection(device, CRASH_DETECTION_TIMEOUT);
        // Closing joins the crash dump collection, which gives up at its timeout.
        device.close();
        REQUIRE(observer.count() == 0);
    }

    dai::Device device;
    REQUIRE_FALSE(device.getOSVersion().empty());
}
