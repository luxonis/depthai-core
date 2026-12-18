#include <httplib.h>

#include <algorithm>
#include <array>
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
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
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

// EventsManager posts protobuf bodies as application/x-www-form-urlencoded (the libcurl default). A ContentReader skips the 8 KiB form body
// limit of cpp-httplib, which a batch of 300 events passes when the OAKAGENT_* environment variables are set.
std::string readBody(const httplib::ContentReader& reader) {
    std::string body;
    reader([&](const char* data, std::size_t size) {
        body.append(data, size);
        return true;
    });
    return body;
}

// Local stand-in for the events service. EventsManager reads DEPTHAI_HUB_EVENTS_BASE_URL once per process, so all test cases share one server.
class FakeEventsServer {
   public:
    std::atomic<int> apiUsageRequests{0};
    // A handler counts its request only after it has recorded the names, so a case that waits for a count can then read eventNames and fileNames.
    std::atomic<int> prepareBatchRequests{0};
    std::atomic<int> eventRequests{0};
    std::atomic<int> eventsStatus{200};
    std::atomic<bool> holdPrepareBatch{false};
    // Holds the second connection check, which starts the upload loop, until the test has queued its data.
    std::atomic<bool> holdApiUsage{true};
    std::mutex namesMutex;
    std::vector<std::string> eventNames;
    std::vector<std::string> fileNames;

    FakeEventsServer() {
        server.Get("/v2/api-usage", [this](const httplib::Request&, httplib::Response& response) {
            if(apiUsageRequests.fetch_add(1) == 1) {
                waitUntil([this]() { return !holdApiUsage.load(); }, std::chrono::seconds(20));
            }
            proto::event::ApiUsage usage;
            usage.mutable_files()->set_max_file_size_bytes(10 * 1024 * 1024);
            usage.mutable_files()->set_remaining_storage_bytes(1024ULL * 1024 * 1024);
            usage.mutable_files()->set_groups_per_allocation(10);
            usage.mutable_files()->set_files_per_group_in_allocation(10);
            usage.mutable_events()->set_events_per_request(500);
            response.set_content(usage.SerializeAsString(), "application/x-protobuf");
        });
        server.Post("/v2/files/prepare-batch", [this](const httplib::Request&, httplib::Response& response, const httplib::ContentReader& reader) {
            proto::event::BatchPrepareFileUpload batch;
            batch.ParseFromString(readBody(reader));
            proto::event::BatchFileUploadResult result;
            for(const auto& group : batch.groups()) {
                std::lock_guard<std::mutex> lock(namesMutex);
                for(const auto& file : group.files()) {
                    fileNames.push_back(file.filename());
                }
                auto* groupResult = result.add_groups();
                for(int i = 0; i < group.files_size(); ++i) {
                    groupResult->add_files()->mutable_rejected()->set_message("rejected by the test server");
                }
            }
            ++prepareBatchRequests;
            waitUntil([this]() { return !holdPrepareBatch.load(); }, std::chrono::seconds(20));
            response.set_content(result.SerializeAsString(), "application/x-protobuf");
        });
        server.Post("/v2/events", [this](const httplib::Request&, httplib::Response& response, const httplib::ContentReader& reader) {
            if(eventsStatus.load() != 200) {
                response.status = eventsStatus.load();
                ++eventRequests;
                return;
            }
            proto::event::BatchUploadEvents batch;
            batch.ParseFromString(readBody(reader));
            proto::event::BatchUploadEventsResult result;
            for(int i = 0; i < batch.events_size(); ++i) {
                {
                    std::lock_guard<std::mutex> lock(namesMutex);
                    eventNames.push_back(batch.events(i).name());
                }
                result.add_events()->mutable_accepted()->set_id("event-" + std::to_string(i));
            }
            ++eventRequests;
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
        holdApiUsage = true;
        std::lock_guard<std::mutex> lock(namesMutex);
        eventNames.clear();
        fileNames.clear();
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
// The server holds that check until the test sets holdApiUsage to false.
void waitForUploadLoop(FakeEventsServer& server) {
    REQUIRE(waitUntil([&]() { return server.apiUsageRequests.load() >= 2; }, std::chrono::seconds(10)));
}

class TempDir {
   public:
    // The random part keeps the name unique when more processes run the test at one time: they can read the same clock value.
    explicit TempDir(const std::string& name)
        : path(std::filesystem::temp_directory_path()
               / (name + "_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "_" + std::to_string(std::random_device{}()))) {
        std::filesystem::create_directories(path);
    }
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
    const std::filesystem::path path;
};

class WorkingDirectory {
   public:
    explicit WorkingDirectory(const std::filesystem::path& path) : previous(std::filesystem::current_path()) {
        std::filesystem::current_path(path);
    }
    ~WorkingDirectory() {
        std::error_code ec;
        std::filesystem::current_path(previous, ec);
    }

   private:
    const std::filesystem::path previous;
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

std::vector<std::string> entryNames(const std::filesystem::path& directory) {
    std::vector<std::string> names;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        names.push_back(entry.path().filename().string());
    }
    std::sort(names.begin(), names.end());
    return names;
}

std::shared_ptr<FileGroup> noteFileGroup() {
    auto fileGroup = std::make_shared<FileGroup>();
    fileGroup->addFile("note", "hello", "text/plain");
    return fileGroup;
}

}  // namespace
#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
TEST_CASE("FileData encodes ImgFrame as JPEG", "[FileData][EventsManager]") {
    auto frame = std::make_shared<ImgFrame>();
    frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
    frame->setData(std::vector<uint8_t>(4 * 4 * 3, 128));

    const auto outputDirectory =
        std::filesystem::temp_directory_path() / ("depthai_events_manager_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    std::filesystem::create_directory(outputDirectory);

    FileData fileData(frame, "frame");
    std::array<unsigned char, 2> signature{};
    const bool fileWritten = fileData.toFile(outputDirectory);
    if(fileWritten) {
        std::ifstream output(outputDirectory / "frame.jpg", std::ios::binary);
        output.read(reinterpret_cast<char*>(signature.data()), signature.size());
    }

    std::filesystem::remove_all(outputDirectory);

    REQUIRE(fileWritten);
    const std::array<unsigned char, 2> jpegSignature{0xFF, 0xD8};
    REQUIRE(signature == jpegSignature);
}
#endif

TEST_CASE("FileGroup throws on null pointer inputs", "[FileGroup][EventsManager]") {
    FileGroup fileGroup;

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    SECTION("addFile with null ImgFrame throws") {
        std::shared_ptr<ImgFrame> nullFrame = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.jpg", nullFrame), std::invalid_argument);
    }
#endif

    SECTION("addFile with null EncodedFrame throws") {
        std::shared_ptr<EncodedFrame> nullFrame = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.jpg", nullFrame), std::invalid_argument);
    }

    SECTION("addFile with null ImgDetections throws") {
        std::shared_ptr<ImgDetections> nullDetections = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addFile("test.json", nullDetections), std::invalid_argument);
    }

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    SECTION("addImageDetectionsPair with null ImgFrame throws") {
        std::shared_ptr<ImgFrame> nullFrame = nullptr;
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", nullFrame, detections), std::invalid_argument);
    }
#endif

    SECTION("addImageDetectionsPair with null EncodedFrame throws") {
        std::shared_ptr<EncodedFrame> nullFrame = nullptr;
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", nullFrame, detections), std::invalid_argument);
    }

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    SECTION("addImageDetectionsPair with null ImgDetections throws") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);
        frame->setData(data);
        std::shared_ptr<ImgDetections> nullDetections = nullptr;
        REQUIRE_THROWS_AS(fileGroup.addImageDetectionsPair("test", frame, nullDetections), std::invalid_argument);
    }
#endif
}

TEST_CASE("FileGroup accepts valid inputs", "[FileGroup][EventsManager]") {
    FileGroup fileGroup;

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    SECTION("addFile with valid ImgFrame works") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);  // Gray image
        frame->setData(data);
        REQUIRE_NOTHROW(fileGroup.addFile("test.jpg", frame));
    }
#endif

    SECTION("addFile with valid ImgDetections works") {
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_NOTHROW(fileGroup.addFile("test.json", detections));
    }

#ifdef DEPTHAI_HAVE_OPENCV_SUPPORT
    SECTION("addImageDetectionsPair with valid inputs works") {
        auto frame = std::make_shared<ImgFrame>();
        frame->setType(ImgFrame::Type::BGR888i).setSize(4, 4);
        std::vector<uint8_t> data(4 * 4 * 3, 128);
        frame->setData(data);
        auto detections = std::make_shared<ImgDetections>();
        REQUIRE_NOTHROW(fileGroup.addImageDetectionsPair("test", frame, detections));
    }
#endif

    SECTION("addFile with string data works") {
        REQUIRE_NOTHROW(fileGroup.addFile("test.txt", "hello world", "text/plain"));
    }
}

TEST_CASE("EventsManager start-up clear removes the cached data of earlier runs and keeps other files in the directory set with setCacheDir",
          "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_startup_clear");
    writeFile(dir.path / "snap_old_1" / "snap.pb", "");
    writeFile(dir.path / "snap_old_1" / "image.txt", "old snap");
    writeFile(dir.path / "event_old_1" / "event.pb", "");
    writeFile(dir.path / "snapshots" / "keep.txt", "user data");
    writeFile(dir.path / "user_data" / "keep.txt", "user data");
    writeFile(dir.path / "notes.txt", "user data");
    writeFile(dir.path / "snap_user" / "keep.txt", "user data");

    EventsManager eventsManager("test-api-key", false);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);
    server.holdApiUsage = false;

    REQUIRE(waitUntil([&]() { return !std::filesystem::exists(dir.path / "snap_old_1") && !std::filesystem::exists(dir.path / "event_old_1"); },
                      std::chrono::seconds(5)));
    std::this_thread::sleep_for(std::chrono::seconds(1));
    CHECK(server.prepareBatchRequests.load() == 0);
    CHECK(server.eventRequests.load() == 0);
    CHECK(std::filesystem::exists(dir.path / "snapshots" / "keep.txt"));
    CHECK(std::filesystem::exists(dir.path / "user_data" / "keep.txt"));
    CHECK(std::filesystem::exists(dir.path / "notes.txt"));
    CHECK(std::filesystem::exists(dir.path / "snap_user" / "keep.txt"));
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
    server.holdApiUsage = false;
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
    server.holdApiUsage = false;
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

TEST_CASE("EventsManager keeps the data that it cached in a relative cache directory that it created", "[EventsManager]") {
    const std::string relativeCacheDir = "cache";
    auto& server = fakeServer();
    server.eventsStatus = 500;
    server.holdPrepareBatch = true;
    TempDir dir("events_manager_relative_dir");
    WorkingDirectory workingDirectory(dir.path);
    const auto cacheDir = dir.path / relativeCacheDir;
    EventsManager eventsManager("test-api-key", false);
    eventsManager.setCacheDir(relativeCacheDir);
    eventsManager.setCacheIfCannotSend(true);
    waitForUploadLoop(server);

    for(int i = 0; i < 3; ++i) {
        REQUIRE(eventsManager.sendSnap("test_snap", noteFileGroup(), {}, {}, nullptr, nullptr).has_value());
    }
    for(int i = 0; i < 300; ++i) {
        REQUIRE(eventsManager.sendEvent("test_event").has_value());
    }
    server.holdApiUsage = false;
    REQUIRE(waitUntil([&]() { return countCacheEntries(cacheDir, "event_", "event.pb") == 300; }, std::chrono::seconds(10)));

    // The rejected snaps are cached after the events, so this is the next use of the cache directory.
    server.holdPrepareBatch = false;
    REQUIRE(waitUntil([&]() { return countCacheEntries(cacheDir, "snap_", "snap.pb") == 3; }, std::chrono::seconds(10)));
    CHECK(countCacheEntries(cacheDir, "event_", "event.pb") == 300);
}

TEST_CASE("EventsManager deletes or uploads the cache entries of an older library version", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_old_entries");
    proto::event::Event event;
    event.set_name("old_event");
    writeFile(dir.path / "event_old_event_1" / "event.pb", event.SerializeAsString());
    event.set_name("old_snap");
    writeFile(dir.path / "snap_old_snap_1" / "snap.pb", event.SerializeAsString());
    writeFile(dir.path / "snap_old_snap_1" / "image.txt", "old snap");

    SECTION("uploadCachedOnStart is false") {
        EventsManager eventsManager("test-api-key", false);
        eventsManager.setCacheDir(dir.path.string());
        waitForUploadLoop(server);
        server.holdApiUsage = false;
        REQUIRE(waitUntil([&]() { return entryNames(dir.path).empty(); }, std::chrono::seconds(5)));
        std::this_thread::sleep_for(std::chrono::seconds(1));
        CHECK(server.prepareBatchRequests.load() == 0);
        CHECK(server.eventRequests.load() == 0);
    }
    SECTION("uploadCachedOnStart is true") {
        EventsManager eventsManager("test-api-key", true);
        eventsManager.setCacheDir(dir.path.string());
        waitForUploadLoop(server);
        server.holdApiUsage = false;
        REQUIRE(waitUntil([&]() { return server.eventRequests.load() == 1 && server.prepareBatchRequests.load() == 1 && entryNames(dir.path).empty(); },
                          std::chrono::seconds(10)));
        std::lock_guard<std::mutex> lock(server.namesMutex);
        CHECK(server.eventNames == std::vector<std::string>{"old_event"});
        CHECK(server.fileNames == std::vector<std::string>{"image"});
    }
}

TEST_CASE("EventsManager waitForPendingUploads waits before the first connection check is done", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_wait");
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);

    REQUIRE(eventsManager.sendEvent("test_event").has_value());
    // The upload loop is still in its first connection check while waitForPendingUploads starts to wait.
    std::thread openLoop([&]() {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        server.holdApiUsage = false;
    });
    CHECK(eventsManager.waitForPendingUploads(10000));
    openLoop.join();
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
    server.holdApiUsage = false;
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
    server.holdApiUsage = false;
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
    server.holdApiUsage = false;

    // The upload loop collects the finished upload (and its exception, if any) in its next iteration, one publish interval (30 s) later.
    // That iteration started with the third request; the destructor waits until it has collected the upload, so no extra wait is needed.
    REQUIRE(waitUntil([&]() { return server.apiUsageRequests.load() >= 3; }, std::chrono::seconds(45)));
    CHECK(server.prepareBatchRequests.load() == 1);
    CHECK(!std::filesystem::exists(cacheDir));
    std::lock_guard<std::mutex> lock(statusMutex);
    REQUIRE(failureStatus.has_value());
    CHECK(failureStatus.value() == SendSnapCallbackStatus::GROUP_CONTAINS_REJECTED_FILES);
}

TEST_CASE("EventsManager caches events with a path separator in the name as one entry in the cache directory", "[EventsManager]") {
    auto& server = fakeServer();
    server.eventsStatus = 500;
    TempDir dir("events_manager_event_names");
    const auto cacheDir = dir.path / "cache";
    const std::vector<std::string> names = {"a/b", "x/../../escaped", "c\\d", std::string("n\0l", 3), "q?*<>|\""};
    {
        EventsManager eventsManager("test-api-key", true);
        eventsManager.setCacheDir(cacheDir.string());
        eventsManager.setCacheIfCannotSend(true);
        waitForUploadLoop(server);
        for(int i = 0; i < 300; ++i) {
            REQUIRE(eventsManager.sendEvent(names.at(i % names.size())).has_value());
        }
        server.holdApiUsage = false;
        REQUIRE(eventsManager.waitForPendingUploads(10000));
    }
    CHECK(entryNames(dir.path) == std::vector<std::string>{"cache"});
    CHECK(countCacheEntries(cacheDir, "event_", "event.pb") == 300);
    for(const auto& entry : std::filesystem::directory_iterator(cacheDir)) {
        CHECK(entryNames(entry.path()) == std::vector<std::string>{"event.pb"});
    }

    server.reset();
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(cacheDir.string());
    waitForUploadLoop(server);
    server.holdApiUsage = false;
    REQUIRE(waitUntil([&]() { return server.eventRequests.load() == 1 && entryNames(cacheDir).empty(); }, std::chrono::seconds(10)));
    std::vector<std::string> uploadedNames;
    {
        std::lock_guard<std::mutex> lock(server.namesMutex);
        uploadedNames = server.eventNames;
    }
    REQUIRE(uploadedNames.size() == 300);
    for(const auto& name : names) {
        CHECK(std::count(uploadedNames.begin(), uploadedNames.end(), name) == 60);
    }
    CHECK(entryNames(dir.path) == std::vector<std::string>{"cache"});
}

TEST_CASE("EventsManager caches a snap with a path separator in its name and file tags as one entry in the cache directory", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_snap_names");
    const auto cacheDir = dir.path / "cache";
    const std::string snapName = "a/../../snap_escaped";
    const std::vector<std::string> fileTags = {"..", "../file_escaped", "dir/name.v1", std::string("n\0l", 3), std::string("n\0l2", 4), "q?*<>|\""};
    {
        EventsManager eventsManager("test-api-key", true);
        eventsManager.setCacheDir(cacheDir.string());
        eventsManager.setCacheIfCannotSend(true);
        waitForUploadLoop(server);
        auto fileGroup = std::make_shared<FileGroup>();
        for(const auto& fileTag : fileTags) {
            fileGroup->addFile(fileTag, "hello", fileTag == ".." ? "application/octet-stream" : "text/plain");
        }
        REQUIRE(eventsManager.sendSnap(snapName, fileGroup, {}, {}, nullptr, nullptr).has_value());
        server.holdApiUsage = false;
        REQUIRE(waitUntil([&]() { return countCacheEntries(cacheDir, "snap_", "snap.pb") == 1; }, std::chrono::seconds(10)));
    }
    CHECK(entryNames(dir.path) == std::vector<std::string>{"cache"});
    const auto entries = entryNames(cacheDir);
    REQUIRE(entries.size() == 1);
    const auto entry = cacheDir / entries.front();
    CHECK(entryNames(entry).size() == 7);
    for(const auto& file : std::filesystem::directory_iterator(entry)) {
        CHECK(file.is_regular_file());
    }
    proto::event::Event event;
    std::ifstream snapFile(entry / "snap.pb", std::ios::binary);
    REQUIRE(event.ParseFromIstream(&snapFile));
    CHECK(event.name() == snapName);

    server.reset();
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(cacheDir.string());
    waitForUploadLoop(server);
    server.holdApiUsage = false;
    REQUIRE(waitUntil([&]() { return server.prepareBatchRequests.load() == 1 && entryNames(cacheDir).empty(); }, std::chrono::seconds(10)));
    std::vector<std::string> uploadedFileNames;
    {
        std::lock_guard<std::mutex> lock(server.namesMutex);
        uploadedFileNames = server.fileNames;
    }
    std::sort(uploadedFileNames.begin(), uploadedFileNames.end());
    CHECK(uploadedFileNames == fileTags);
    CHECK(entryNames(dir.path) == std::vector<std::string>{"cache"});
}

TEST_CASE("EventsManager uploads a cached snap with the original file tags", "[EventsManager][stress]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_snap_tags");
    const std::vector<std::pair<std::string, std::string>> files = {
        {"frame.v2", "application/octet-stream"}, {"same", "text/plain"}, {"same", "text/plain"}, {std::string(200, 'x'), "text/plain"}};
    {
        EventsManager eventsManager("test-api-key", true);
        eventsManager.setCacheDir(dir.path.string());
        eventsManager.setCacheIfCannotSend(true);
        waitForUploadLoop(server);
        auto fileGroup = std::make_shared<FileGroup>();
        for(const auto& [tag, mime] : files) {
            fileGroup->addFile(tag, "hello", mime);
        }
        REQUIRE(eventsManager.sendSnap("snap", fileGroup, {}, {}, nullptr, nullptr).has_value());
        server.holdApiUsage = false;
        REQUIRE(waitUntil([&]() { return countCacheEntries(dir.path, "snap_", "snap.pb") == 1; }, std::chrono::seconds(10)));
    }
    server.reset();
    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);
    server.holdApiUsage = false;
    REQUIRE(waitUntil([&]() { return server.prepareBatchRequests.load() == 1; }, std::chrono::seconds(10)));
    std::vector<std::string> uploaded;
    {
        std::lock_guard<std::mutex> lock(server.namesMutex);
        uploaded = server.fileNames;
    }
    std::sort(uploaded.begin(), uploaded.end());
    std::vector<std::string> expected;
    for(const auto& file : files) expected.push_back(file.first);
    std::sort(expected.begin(), expected.end());
    CHECK(uploaded == expected);
}

TEST_CASE("EventsManager uploads a cached snap without the files that it cannot read", "[EventsManager]") {
    auto& server = fakeServer();
    TempDir dir("events_manager_unreadable_file");
    proto::event::Event event;
    event.set_name("old_snap");
    writeFile(dir.path / "snap_old_1" / "snap.pb", event.SerializeAsString());
    writeFile(dir.path / "snap_old_1" / "image.txt", "old snap");
    writeFile(dir.path / "snap_old_1" / "locked.txt", "locked");
    std::filesystem::permissions(dir.path / "snap_old_1" / "locked.txt", std::filesystem::perms::none);
    if(std::ifstream(dir.path / "snap_old_1" / "locked.txt")) {
        SKIP("The test runs as a user that can read a file without read permission");
    }

    EventsManager eventsManager("test-api-key", true);
    eventsManager.setCacheDir(dir.path.string());
    waitForUploadLoop(server);
    server.holdApiUsage = false;
    REQUIRE(waitUntil([&]() { return server.prepareBatchRequests.load() == 1 && entryNames(dir.path).empty(); }, std::chrono::seconds(10)));
    std::lock_guard<std::mutex> lock(server.namesMutex);
    CHECK(server.fileNames == std::vector<std::string>{"image"});
}
