// EventsManager sends protobuf bodies without a Content-Type, so cpp-httplib applies its 8 KiB form body limit to them. The OAKAGENT_* environment
// variables are copied into every event, so a batch of 300 events can pass that limit.
#define CPPHTTPLIB_FORM_URL_ENCODED_PAYLOAD_MAX_LENGTH (16 * 1024 * 1024)
#include <httplib.h>

#include <atomic>
#include <catch2/catch_all.hpp>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "depthai/pipeline/datatype/EncodedFrame.hpp"
#include "depthai/pipeline/datatype/ImgDetections.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/schemas/Event.pb.h"
#include "depthai/utility/EventsManager.hpp"

using namespace dai;
using namespace dai::utility;

namespace {

bool waitUntil(const std::function<bool()>& condition, std::chrono::milliseconds timeout) {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while(!condition()) {
        if(std::chrono::steady_clock::now() > deadline) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return true;
}

// Local stand-in for the events service. EventsManager reads DEPTHAI_HUB_EVENTS_BASE_URL once per process, so all test cases share one server.
class FakeEventsServer {
   public:
    std::atomic<int> apiUsageRequests{0};
    std::atomic<int> prepareBatchRequests{0};
    std::atomic<int> eventRequests{0};
    std::atomic<int> eventsStatus{200};
    std::atomic<bool> holdPrepareBatch{false};

    FakeEventsServer() {
        server.Get("/v2/api-usage", [this](const httplib::Request&, httplib::Response& response) {
            // Hold the first connection check of the upload loop, so that a test can set up the manager and queue data before the loop runs.
            if(apiUsageRequests.fetch_add(1) == 1) {
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
            }
            proto::event::ApiUsage usage;
            usage.mutable_files()->set_max_file_size_bytes(10 * 1024 * 1024);
            usage.mutable_files()->set_remaining_storage_bytes(1024ULL * 1024 * 1024);
            usage.mutable_files()->set_groups_per_allocation(10);
            usage.mutable_files()->set_files_per_group_in_allocation(10);
            usage.mutable_events()->set_events_per_request(500);
            response.set_content(usage.SerializeAsString(), "application/x-protobuf");
        });
        server.Post("/v2/files/prepare-batch", [this](const httplib::Request& request, httplib::Response& response) {
            ++prepareBatchRequests;
            waitUntil([this]() { return !holdPrepareBatch.load(); }, std::chrono::seconds(20));
            proto::event::BatchPrepareFileUpload batch;
            batch.ParseFromString(request.body);
            proto::event::BatchFileUploadResult result;
            for(const auto& group : batch.groups()) {
                auto* groupResult = result.add_groups();
                for(int i = 0; i < group.files_size(); ++i) {
                    groupResult->add_files()->mutable_rejected()->set_message("rejected by the test server");
                }
            }
            response.set_content(result.SerializeAsString(), "application/x-protobuf");
        });
        server.Post("/v2/events", [this](const httplib::Request& request, httplib::Response& response) {
            ++eventRequests;
            if(eventsStatus.load() != 200) {
                response.status = eventsStatus.load();
                return;
            }
            proto::event::BatchUploadEvents batch;
            batch.ParseFromString(request.body);
            proto::event::BatchUploadEventsResult result;
            for(int i = 0; i < batch.events_size(); ++i) {
                result.add_events()->mutable_accepted()->set_id("event-" + std::to_string(i));
            }
            response.set_content(result.SerializeAsString(), "application/x-protobuf");
        });
        port = server.bind_to_any_port("127.0.0.1");
        listener = std::thread([this]() { server.listen_after_bind(); });
        server.wait_until_ready();
    }

    ~FakeEventsServer() {
        server.stop();
        listener.join();
    }

    void reset() {
        apiUsageRequests = 0;
        prepareBatchRequests = 0;
        eventRequests = 0;
        eventsStatus = 200;
        holdPrepareBatch = false;
    }

    std::string url() const {
        return "http://127.0.0.1:" + std::to_string(port);
    }

   private:
    httplib::Server server;
    std::thread listener;
    int port = 0;
};

FakeEventsServer& fakeServer() {
    static FakeEventsServer server;
#ifdef _WIN32
    static const bool urlSet = ::_putenv_s("DEPTHAI_HUB_EVENTS_BASE_URL", server.url().c_str()) == 0;
#else
    static const bool urlSet = ::setenv("DEPTHAI_HUB_EVENTS_BASE_URL", server.url().c_str(), 1) == 0;
#endif
    REQUIRE(urlSet);
    server.reset();
    return server;
}

// The upload loop sends its first connection check after the configuration limits are fetched; from then on sendSnap/sendEvent accept data.
void waitForUploadLoop(FakeEventsServer& server) {
    REQUIRE(waitUntil([&]() { return server.apiUsageRequests.load() >= 2; }, std::chrono::seconds(10)));
}

class TempDir {
   public:
    explicit TempDir(const std::string& name)
        : path(std::filesystem::temp_directory_path() / (name + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()))) {
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
    const std::filesystem::path path;
};

void writeFile(const std::filesystem::path& path, const std::string& content) {
    std::filesystem::create_directories(path.parent_path());
    std::ofstream(path) << content;
}

// A cache directory that cannot be created, also when the test runs as root: its parent is a regular file.
std::filesystem::path unwritableCacheDir(const TempDir& dir) {
    writeFile(dir.path / "not_a_directory", "x");
    return dir.path / "not_a_directory" / "cache";
}

int countCacheEntries(const std::filesystem::path& directory, const std::string& prefix, const std::string& markerFile) {
    int count = 0;
    std::error_code ec;
    for(std::filesystem::directory_iterator it(directory, ec), end; !ec && it != end; it.increment(ec)) {
        if(it->path().filename().string().rfind(prefix, 0) == 0 && std::filesystem::is_regular_file(it->path() / markerFile)) {
            ++count;
        }
    }
    return count;
}

std::shared_ptr<FileGroup> noteFileGroup() {
    auto fileGroup = std::make_shared<FileGroup>();
    fileGroup->addFile("note", "hello", "text/plain");
    return fileGroup;
}

}  // namespace

TEST_CASE("FileGroup throws on null pointer inputs", "[FileGroup][EventsManager]") {
    FileGroup fileGroup;

    SECTION("addFile with null ImgFrame throws") {
        std::shared_ptr<ImgFrame> nullFrame = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.jpg", nullFrame), std::invalid_argument);
    }

    SECTION("addFile with null EncodedFrame throws") {
        std::shared_ptr<EncodedFrame> nullFrame = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.jpg", nullFrame), std::invalid_argument);
    }

    SECTION("addFile with null ImgDetections throws") {
        std::shared_ptr<ImgDetections> nullDetections = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.json", nullDetections), std::invalid_argument);
    }

    SECTION("addImageDetectionsPair with null ImgFrame throws") {
        std::shared_ptr<ImgFrame> nullFrame = nullptr;
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", nullFrame, detections), std::invalid_argument);
    }

    SECTION("addImageDetectionsPair with null EncodedFrame throws") {
        std::shared_ptr<EncodedFrame> nullFrame = nullptr;
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", nullFrame, detections), std::invalid_argument);
    }

    SECTION("addImageDetectionsPair with null ImgDetections throws") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);
        frame->setData(data);
        std::shared_ptr<ImgDetections> nullDetections = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", frame, nullDetections), std::invalid_argument);
    }
}

TEST_CASE("FileGroup accepts valid inputs", "[FileGroup][EventsManager]") {
    FileGroup fileGroup;

    SECTION("addFile with valid ImgFrame works") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);  // Gray image
        frame->setData(data);
        REQUIRE_NOTHROW(fileGroup.addFile("test.jpg", frame));
    }

    SECTION("addFile with valid ImgDetections works") {
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_NOTHROW(fileGroup.addFile("test.json", detections));
    }

    SECTION("addImageDetectionsPair with valid inputs works") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);
        frame->setData(data);
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_NOTHROW(fileGroup.addImageDetectionsPair("test", frame, detections));
    }

    SECTION("addFile with string data works") {
        REQUIRE_NOTHROW(fileGroup.addFile("test.txt", "hello world", "text/plain"));
    }
}

TEST_CASE("EventsManager start-up clear removes only its own cached data in the directory set with setCacheDir", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_startup_clear");
    writeFile(dir.path / "snap_old_1" / "snap.pb", "");
    writeFile(dir.path / "snap_old_1" / "image.txt", "old snap");
    writeFile(dir.path / "event_old_1" / "event.pb", "");
    writeFile(dir.path / "snapshots" / "keep.txt", "user data");
    writeFile(dir.path / "user_data" / "keep.txt", "user data");
    writeFile(dir.path / "notes.txt", "user data");

    EventsManager eventsManager("test-api-key", false);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);

    REQUIRE(waitUntil([&]() { return !std::filesystem::exists(dir.path / "snap_old_1"); }, std::chrono::seconds(5)));
    std::this_thread::sleep_for(std::chrono::seconds(1));
    CHECK(server.prepareBatchRequests.load() == 0);
    CHECK(server.eventRequests.load() == 0);
    CHECK(!std::filesystem::exists(dir.path / "event_old_1"));
    CHECK(std::filesystem::exists(dir.path / "snapshots" / "keep.txt"));
    CHECK(std::filesystem::exists(dir.path / "user_data" / "keep.txt"));
    CHECK(std::filesystem::exists(dir.path / "notes.txt"));
}

TEST_CASE("EventsManager start-up clear applies to a directory set with setCacheDir after the start", "[EventsManager]") {
    auto& server = fakeServer();
    server.holdPrepareBatch = true;
    TempDir firstDir("events_manager_first_dir");
    TempDir lateDir("events_manager_late_dir");
    writeFile(lateDir.path / "snap_old_1" / "snap.pb", "");
    writeFile(lateDir.path / "snap_old_1" / "image.txt", "old snap");
    writeFile(lateDir.path / "event_old_1" / "event.pb", "");
    writeFile(lateDir.path / "notes.txt", "user data");

    EventsManager eventsManager("test-api-key", false);
    eventsManager.setCacheDir(firstDir.path.string());
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);
    REQUIRE(eventsManager.sendSnap("test_snap", noteFileGroup(), {}, {}, nullptr, nullptr).has_value());
    REQUIRE(waitUntil([&]() { return server.prepareBatchRequests.load() == 1; }, std::chrono::seconds(10)));

    // The server rejects the snap, so it is cached in the directory that is set when the rejection arrives.
    eventsManager.setCacheDir(lateDir.path.string());
    server.holdPrepareBatch = false;
    REQUIRE(waitUntil([&]() { return !std::filesystem::exists(lateDir.path / "snap_old_1") && countCacheEntries(lateDir.path, "snap_", "snap.pb") == 1; },
                      std::chrono::seconds(10)));
    CHECK(!std::filesystem::exists(lateDir.path / "event_old_1"));
    CHECK(std::filesystem::exists(lateDir.path / "notes.txt"));
    CHECK(server.prepareBatchRequests.load() == 1);
    CHECK(server.eventRequests.load() == 0);
}

TEST_CASE("EventsManager keeps the data that it cached when setCacheDir names the same directory again", "[EventsManager]") {
    auto& server = fakeServer();
    server.eventsStatus = 500;
    server.holdPrepareBatch = true;
    TempDir dir("events_manager_same_dir");
    TempDir otherDir("events_manager_other_dir");
    EventsManager eventsManager("test-api-key", false);
    eventsManager.setCacheDir(dir.path.string());
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);

    REQUIRE(eventsManager.sendSnap("test_snap", noteFileGroup(), {}, {}, nullptr, nullptr).has_value());
    for(int i = 0; i < 300; ++i) {
        REQUIRE(eventsManager.sendEvent("test_event").has_value());
    }
    REQUIRE(waitUntil([&]() { return countCacheEntries(dir.path, "event_", "event.pb") == 300; }, std::chrono::seconds(10)));

    SECTION("Another spelling of the same directory") {
        eventsManager.setCacheDir(dir.path.string() + "/");
    }
    SECTION("Another directory, then the same directory") {
        eventsManager.setCacheDir(otherDir.path.string());
        eventsManager.setCacheDir(dir.path.string());
    }

    // The rejected snap is cached after the setCacheDir calls, so this is the next use of the cache directory.
    server.holdPrepareBatch = false;
    REQUIRE(waitUntil([&]() { return countCacheEntries(dir.path, "snap_", "snap.pb") == 1; }, std::chrono::seconds(10)));
    CHECK(countCacheEntries(dir.path, "event_", "event.pb") == 300);
}

TEST_CASE("EventsManager waitForPendingUploads waits before the first connection check is done", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_wait");
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);

    REQUIRE(eventsManager.sendEvent("test_event").has_value());
    CHECK(eventsManager.waitForPendingUploads(10000));
    CHECK(server.eventRequests.load() == 1);
}

TEST_CASE("EventsManager caches events when the events service fails", "[EventsManager]") {
    auto& server = fakeServer();
    server.eventsStatus = 500;
    TempDir dir("events_manager_cache_events");
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(dir.path.string());
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);

    for(int i = 0; i < 300; ++i) {
        REQUIRE(eventsManager.sendEvent("test_event").has_value());
    }
    REQUIRE(eventsManager.waitForPendingUploads(10000));
    CHECK(server.eventRequests.load() == 1);
    int cachedEvents = 0;
    for(const auto& entry : std::filesystem::directory_iterator(dir.path)) {
        if(entry.path().filename().string().rfind("event_", 0) == 0 && std::filesystem::exists(entry.path() / "event.pb")) {
            ++cachedEvents;
        }
    }
    CHECK(cachedEvents == 300);
}

TEST_CASE("EventsManager drops events when the cache directory cannot be created", "[EventsManager]") {
    auto& server = fakeServer();
    server.eventsStatus = 500;
    TempDir dir("events_manager_unwritable_events");
    const auto cacheDir = unwritableCacheDir(dir);
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(cacheDir.string());
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);

    for(int i = 0; i < 300; ++i) {
        REQUIRE(eventsManager.sendEvent("test_event").has_value());
    }
    CHECK(eventsManager.waitForPendingUploads(10000));
    CHECK(server.eventRequests.load() == 1);
    CHECK(!std::filesystem::exists(cacheDir));
}

TEST_CASE("EventsManager drops a snap when the cache directory cannot be created", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_unwritable_snaps");
    const auto cacheDir = unwritableCacheDir(dir);
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(cacheDir.string());
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);

    std::mutex statusMutex;
    std::optional<SendSnapCallbackStatus> failureStatus;
    auto fileGroup = std::make_shared<FileGroup>();
    fileGroup->addFile("note", "hello", "text/plain");
    REQUIRE(eventsManager
                .sendSnap("test_snap",
                          fileGroup,
                          {},
                          {},
                          nullptr,
                          [&](SendSnapCallbackResult result) {
                              std::lock_guard<std::mutex> lock(statusMutex);
                              failureStatus = result.uploadStatus;
                          })
                .has_value());

    // The upload loop collects the finished upload (and its exception, if any) in its next iteration, one publish interval (30 s) later.
    REQUIRE(waitUntil([&]() { return server.apiUsageRequests.load() >= 3; }, std::chrono::seconds(45)));
    std::this_thread::sleep_for(std::chrono::seconds(1));
    CHECK(server.prepareBatchRequests.load() == 1);
    CHECK(!std::filesystem::exists(cacheDir));
    std::lock_guard<std::mutex> lock(statusMutex);
    REQUIRE(failureStatus.has_value());
    CHECK(failureStatus.value() == SendSnapCallbackStatus::GROUP_CONTAINS_REJECTED_FILES);
}
