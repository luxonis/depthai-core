#define CPPHTTPLIB_LISTEN_BACKLOG 128
#include <httplib.h>

#include <condition_variable>
#include <filesystem>
#include <fstream>

#include "../../../helpers/law_test.hpp"
#include "depthai/schemas/Event.pb.h"
#include "depthai/utility/EventsManager.hpp"

namespace {

namespace fs = std::filesystem;
namespace event = dai::proto::event;
using dai::utility::EventsManager;
using dai::utility::FileGroup;
using Status = dai::utility::SendSnapCallbackStatus;

template <auto PublishInterval, auto RetryPolicy>
struct ShortPauses {
    friend void shortenPauses(EventsManager& manager) {
        manager.*PublishInterval = 0;
        (manager.*RetryPolicy).maxAttempts = 3;
        (manager.*RetryPolicy).baseDelay = std::chrono::milliseconds(1);
    }
};
void shortenPauses(EventsManager& manager);
template struct ShortPauses<&EventsManager::publishInterval, &EventsManager::uploadRetryPolicy>;

void setEnvironment(const char* name, const std::string& value) {
#ifdef _WIN32
    REQUIRE(::_putenv_s(name, value.c_str()) == 0);
#else
    REQUIRE(::setenv(name, value.c_str(), 1) == 0);
#endif
}

struct File {
    std::string tag, mime, bytes;
    bool operator<(const File& o) const {
        return std::tie(tag, mime, bytes) < std::tie(o.tag, o.mime, o.bytes);
    }
    bool operator==(const File& o) const {
        return std::tie(tag, mime, bytes) == std::tie(o.tag, o.mime, o.bytes);
    }
};
struct Item {
    std::string name;
    std::vector<std::string> tags;
    std::map<std::string, std::string> extras;
    std::multiset<File> files;
    auto all() const {
        return std::tie(name, tags, extras, files);
    }
    bool operator<(const Item& o) const {
        return all() < o.all();
    }
    bool operator==(const Item& o) const {
        return all() == o.all();
    }
};
using Items = std::multiset<Item>;

Item withoutFiles(const event::Event& e) {
    return {e.name(), {e.tags().begin(), e.tags().end()}, {e.extras().begin(), e.extras().end()}, {}};
}
std::string bodyOf(const httplib::ContentReader& reader) {
    std::string body;
    reader([&](const char* data, size_t size) {
        body.append(data, size);
        return true;
    });
    return body;
}

constexpr int NO_LIMIT = std::numeric_limits<int>::max();
struct Service {
    bool online = true, holdsFiles = false, rejects = true, extraGroup = false, answersWithoutEnd = false;
    int groupsPerBatch = 1, filesPerGroup = 10, eventsPerRequest = 500, eventsStatus = 200, prepareFailures = 0, putFailures = 0;
    int usageAnswers = 0;
    std::string key = "of no manager";

    int usageRequests = 0, eventRequests = 0, puts = 0;
    Items items;
    std::vector<std::string> prepared;
    std::set<std::string> keys, mistakes;
    std::map<std::string, File> files;
};

class Server {
   public:
    struct Locked {
        std::unique_lock<std::recursive_mutex> lock;
        Service& service;
        Service* operator->() const {
            return &service;
        }
    };
    Locked operator->() {
        return {std::unique_lock<std::recursive_mutex>(mutex), service};
    }
    void change(const std::function<void(Service&)>& set) {
        const std::lock_guard<std::recursive_mutex> lock(mutex);
        set(service);
        changed.notify_all();
    }
    void waitUntil(const std::function<bool(const Service&)>& condition) {
        std::unique_lock<std::recursive_mutex> lock(mutex);
        REQUIRE(changed.wait_for(lock, std::chrono::seconds(20), [&] { return condition(service); }));
    }
    static Server& fresh() {
        static Server server;
        server.change([](Service& s) { s = Service(); });
        return server;
    }

   private:
    Server() {
        http.Get("/v2/api-usage", [this](const httplib::Request& q, httplib::Response& r) { answerUsage(q, r); });
        http.Post("/v2/files/prepare-batch", [this](const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& c) { prepare(q, r, c); });
        http.Put("/put/(.*)", [this](const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& c) { put(q, r, c); });
        http.Post("/v2/events", [this](const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& c) { takeEvents(q, r, c); });
        url = "http://127.0.0.1:" + std::to_string(http.bind_to_any_port("127.0.0.1"));
        thread = std::thread([this] { http.listen_after_bind(); });
        http.wait_until_ready();
        setEnvironment("DEPTHAI_HUB_EVENTS_BASE_URL", url);
        setEnvironment("DEPTHAI_HUB_API_KEY", "key of the environment");
        setEnvironment("OAKAGENT_APP_ID", "app");
        setEnvironment("OAKAGENT_CONTAINER_ID", "container");
        setEnvironment("OAKAGENT_APP_IDENTIFIER", "identifier");
    }
    ~Server() {
        change([](Service& s) {
            s.usageAnswers = NO_LIMIT;
            s.holdsFiles = false;
        });
        http.stop();
        thread.join();
    }
    bool isFromAnotherManager(const httplib::Request& q, httplib::Response& r) {
        const auto key = q.get_header_value("Authorization");
        service.keys.insert(key);
        r.status = 503;
        const bool takesEachKey = service.key.empty();
        return !takesEachKey && key != "Bearer " + service.key;
    }
    void expect(bool good, const std::string& rule) {
        if(!good) service.mistakes.insert(rule);
    }

    void answerUsage(const httplib::Request& q, httplib::Response& r) {
        std::unique_lock<std::recursive_mutex> lock(mutex);
        if(isFromAnotherManager(q, r)) return;
        const int number = ++service.usageRequests;
        changed.notify_all();
        changed.wait(lock, [&] { return number <= service.usageAnswers || isFromAnotherManager(q, r); });
        const bool first = number == 1;
        if(isFromAnotherManager(q, r) || (!service.online && !first)) return;
        r.status = 200;
        if(service.answersWithoutEnd && !first) {
            r.set_chunked_content_provider(PROTOBUF, [](size_t, httplib::DataSink& sink) { return sink.write("x", 1); });
            return;
        }
        event::ApiUsage usage;
        usage.mutable_files()->set_max_file_size_bytes(1 << 20);
        usage.mutable_files()->set_remaining_storage_bytes(1 << 30);
        usage.mutable_files()->set_groups_per_allocation(static_cast<uint32_t>(service.groupsPerBatch));
        usage.mutable_files()->set_files_per_group_in_allocation(static_cast<uint32_t>(service.filesPerGroup));
        usage.mutable_events()->set_events_per_request(static_cast<uint32_t>(service.eventsPerRequest));
        r.set_content(usage.SerializeAsString(), PROTOBUF);
    }
    void prepare(const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& reader) {
        event::BatchPrepareFileUpload batch;
        const bool parsed = batch.ParseFromString(bodyOf(reader));
        std::unique_lock<std::recursive_mutex> lock(mutex);
        expect(parsed, "valid BatchPrepareFileUpload protobuf");
        changed.wait(lock, [&] { return !service.holdsFiles || isFromAnotherManager(q, r); });
        if(isFromAnotherManager(q, r)) return;
        expect(batch.groups_size() <= service.groupsPerBatch, "at most the allowed groups in one request");
        if(service.prepareFailures > 0) {
            --service.prepareFailures;
            return;
        }
        event::BatchFileUploadResult result;
        for(const auto& group : batch.groups()) {
            const auto isRejected = [&](const std::string& start) {
                return [this, start](const event::PrepareFileUpload& file) { return service.rejects && file.filename().rfind(start, 0) == 0; };
            };
            auto* groupResult = result.add_groups();
            for(const auto& file : group.files()) {
                service.prepared.push_back(file.filename());
                const auto wantedClass = file.mime_type().rfind("image/", 0) == 0                       ? event::IMAGE_COLOR
                                         : file.mime_type().find("SnapAnnotation") != std::string::npos ? event::ANNOTATION
                                                                                                        : event::UNKNOWN_FILE;
                expect(file.classification() == wantedClass, "the class of " + file.mime_type());
            }
            if(std::any_of(group.files().begin(), group.files().end(), isRejected("group"))) {
                groupResult->mutable_rejected();
                continue;
            }
            for(const auto& file : group.files()) {
                auto* fileResult = groupResult->add_files();
                if(isRejected("reject")(file)) {
                    fileResult->mutable_rejected();
                    continue;
                }
                const auto id = std::to_string(service.files.size());
                service.files[id] = {file.filename(), file.mime_type(), file.checksum() + " " + std::to_string(file.size())};
                fileResult->mutable_accepted()->set_id(id);
                fileResult->mutable_accepted()->set_upload_url(url + "/put/" + service.key + "/" + id);
            }
        }
        if(service.extraGroup) result.add_groups();
        r.status = batch.groups_size() % 2 == 1 ? 200 : 201;
        r.set_content(result.SerializeAsString(), PROTOBUF);
    }
    void put(const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& reader) {
        const auto bytes = bodyOf(reader);
        const std::lock_guard<std::recursive_mutex> lock(mutex);
        const std::string path = q.matches[1];
        r.status = 503;
        if(path.rfind(service.key + "/", 0) != 0) return;
        ++service.puts;
        if(service.putFailures > 0) {
            --service.putFailures;
            return;
        }
        auto& file = service.files.at(path.substr(path.find('/') + 1));
        expect(q.get_header_value("Content-Type") == file.mime, "the type of a file");
        const std::string helloSha256 = "2cf24dba5fb0a30e26e83b2ac5b9e29e1b161e5c1fa7425e73043362938b9824";
        const auto checksum = file.bytes.substr(0, helloSha256.size()), size = file.bytes.substr(helloSha256.size() + 1);
        expect(size == std::to_string(bytes.size()), "the size of a file");
        expect((bytes == "hello") == (checksum == helloSha256), "the checksum of a file");
        file.bytes = bytes;
        r.status = bytes.size() % 2 == 1 ? 200 : 201;
    }
    void takeEvents(const httplib::Request& q, httplib::Response& r, const httplib::ContentReader& reader) {
        event::BatchUploadEvents batch;
        const bool parsed = batch.ParseFromString(bodyOf(reader));
        const std::lock_guard<std::recursive_mutex> lock(mutex);
        expect(parsed, "valid BatchUploadEvents protobuf");
        if(isFromAnotherManager(q, r)) return;
        ++service.eventRequests;
        expect(batch.events_size() <= service.eventsPerRequest, "at most the allowed events in one request");
        if(service.eventsStatus != 200) {
            r.status = service.eventsStatus;
            return;
        }
        event::BatchUploadEventsResult result;
        for(const auto& e : batch.events()) {
            const bool isFromTheDiskOfTheTest = e.name().rfind("old", 0) == 0;
            expect(isFromTheDiskOfTheTest ? e.created_at() == 0 : std::abs(e.created_at() - std::time(nullptr)) < 60, "the time of an event");
            expect(isFromTheDiskOfTheTest || (e.source_app_id() == "app" && e.source_app_identifier() == "identifier"), "the source of an event");
            if(e.name().rfind("refuse", 0) == 0) {
                result.add_events()->mutable_rejected();
                continue;
            }
            auto item = withoutFiles(e);
            for(const auto& file : e.associate_files())
                item.files.insert(service.files.count(file.id()) == 1 ? service.files[file.id()] : File{file.id(), "", ""});
            service.items.insert(item);
            result.add_events()->mutable_accepted()->set_id("id of " + e.name());
        }
        r.status = 200;
        r.set_content(result.SerializeAsString(), PROTOBUF);
    }

    static constexpr auto PROTOBUF = "application/x-protobuf";
    std::recursive_mutex mutex;
    std::condition_variable_any changed;
    Service service;
    httplib::Server http;
    std::string url;
    std::thread thread;
};

struct Client {
    Server& server;
    std::multiset<Status> results;
    std::unique_ptr<EventsManager> manager;

    Client(Server& s, const fs::path& cacheDir, bool uploadCached, bool cache = true) : server(s) {
        static int number = 0;
        const auto key = "key" + std::to_string(++number);
        server.change([&](Service& x) {
            x.key = key;
            x.usageRequests = x.usageAnswers = 0;
        });
        if(uploadCached)
            manager = std::make_unique<EventsManager>(key, true);
        else if(number % 2 == 0)
            manager = std::make_unique<EventsManager>(key);
        else
            manager = std::make_unique<EventsManager>(key.c_str());
        manager->setCacheDir(cacheDir.string());
        if(cache) manager->setCacheIfCannotSend(true);
        pass();
        shortenPauses(*manager);
    }
    ~Client() {
        server.change([](Service& s) {
            s.online = s.holdsFiles = false;
            s.usageAnswers = NO_LIMIT;
        });
        manager.reset();
        CHECK(server->mistakes == std::set<std::string>());
    }
    void pass() {
        server.waitUntil([](const Service& s) { return s.usageRequests == s.usageAnswers + 1; });
        server.change([](Service& s) { ++s.usageAnswers; });
        server.waitUntil([](const Service& s) { return s.usageRequests == s.usageAnswers + 1; });
    }
    bool passUntil(const std::function<bool()>& condition) {
        return soon([&] {
            if(!condition()) pass();
            return condition();
        });
    }
    bool passUntilNothingWaits() {
        return passUntil([&] { return manager->waitForPendingUploads(1); });
    }
    void send(const Item& item, const std::vector<File>& files) {
        const auto id = std::make_shared<std::string>();
        const auto callback = [&](bool good) {
            return [this, item, id, good](const dai::utility::SendSnapCallbackResult& r) {
                event::Event e;
                const bool isItem = e.ParseFromString(r.snapPayload) && withoutFiles(e) == item && e.created_at() == r.snapTimestamp && r.snapName == item.name;
                const auto hubId = good ? std::optional<std::string>("id of " + item.name) : std::nullopt;
                server.change([&](Service& s) {
                    results.insert(r.uploadStatus);
                    if(!isItem || r.snapLocalID != *id || r.snapHubID != hubId || good != (r.uploadStatus == Status::SUCCESS))
                        s.mistakes.insert("callback of " + item.name);
                });
            };
        };
        const auto group = std::make_shared<FileGroup>();
        for(const auto& file : files) group->addFile(file.tag, file.bytes, file.mime);
        const std::vector<std::string> tagsOfTheUser(item.tags.begin() + 1, item.tags.end());
        const auto localId = manager->sendSnap(item.name, group, tagsOfTheUser, {item.extras.begin(), item.extras.end()}, callback(true), callback(false));
        REQUIRE(localId.has_value());
        *id = *localId;
    }
};

struct Folder {
    const fs::path before = fs::current_path(), path = fs::temp_directory_path() / ("events_law_" + std::to_string(std::random_device{}()));
    Folder() {
        REQUIRE(fs::create_directory(path));
        fs::current_path(path);
    }
    ~Folder() {
        fs::current_path(before);
        std::error_code error;
        fs::remove_all(path, error);
    }
};
void write(const fs::path& path, const std::string& bytes) {
    fs::create_directories(path.parent_path());
    std::ofstream(path, std::ios::binary) << bytes;
}
std::string eventFile(const std::string& name) {
    event::Event e;
    e.set_name(name);
    return e.SerializeAsString();
}
size_t entries(const fs::path& directory) {
    return static_cast<size_t>(std::distance(fs::directory_iterator(directory), {}));
}

const std::vector<std::string> SPECIAL_TEXTS = {
    "..", "a/b", "x/../../escaped", "../file", "c\\d", std::string("n\0l", 3), std::string("n\0l2", 4), "q?*<>|\"", "frame.v2", "%2F", "same", "\xC3\xA9"};
struct Texts {
    Rand& r;
    size_t count = 0;
    std::string next(size_t longest) {
        const size_t n = count++;
        if(n % 3 == 0) return SPECIAL_TEXTS[n / 3 % SPECIAL_TEXTS.size()];
        auto text = n % 3 == 1 ? SPECIAL_TEXTS[n / 3 % SPECIAL_TEXTS.size()] : "";
        for(int i = r.integer(1, static_cast<int>(longest - text.size())); i > 0; --i) text += static_cast<char>(r.integer(1, 127));
        return text;
    }
};

}  // namespace

TEST_CASE("a snap is uploaded, cached or refused, and the cached snaps and events come back complete") {
    enum class Cache { GOOD, OFF, NO_DIRECTORY };
    const auto cache = GENERATE(Cache::GOOD, Cache::OFF, Cache::NO_DIRECTORY);
    CAPTURE(static_cast<int>(cache));
    auto& server = Server::fresh();
    const Folder folder;
    const auto parent = folder.path / "cache", cacheDir = parent / "events";
    if(cache == Cache::NO_DIRECTORY) write(parent, "no directory can be made here");
    Items uploaded, cached;
    size_t sent = 0;
    {
        server->online = false;
        Client client(server, cacheDir, true, cache != Cache::OFF);
        Rand r(7);
        Texts texts{r};
        for(; sent < 24; ++sent) {
            const auto answer = std::array<std::string, 3>{"", "reject", "group"}[sent % 3];
            std::vector<File> files;
            for(int k = r.integer(1, 3); k > 0; --k) {
                const auto tag = (files.empty() ? answer : "") + texts.next(70);
                const auto mime = r.integer(0, 1) == 0 ? "text/plain" : "application/octet-stream";
                files.push_back({tag, mime, r.integer(0, 1) == 0 ? "hello" : texts.next(1000)});
            }
            if(sent == 1) files = {{"reject" + std::string(240, 'x'), "text/plain", "hello"}, {"same", "text/plain", "a"}, {"same", "text/plain", "b"}};
            for(size_t k = sent / 3 * 3; answer == "reject" && k < std::min(sent / 3 * 3 + 3, SPECIAL_TEXTS.size()); ++k)
                files.push_back({SPECIAL_TEXTS[k], k % 2 == 0 ? "application/octet-stream" : "text/plain", "hello"});
            Item item{texts.next(50), {"snap", texts.next(50)}, {{"key", texts.next(90)}}, {}};
            client.send(item, files);
            item.files = {files.begin(), files.end()};
            if(answer.empty()) uploaded.insert(item);
            if(answer == "reject") cached.insert(item);
        }
        CHECK(client.passUntilNothingWaits());
        CHECK(client.results.size() == sent);
        CHECK(client.results.count(Status::SUCCESS) == uploaded.size());
        CHECK(client.results.count(Status::GROUP_CONTAINS_REJECTED_FILES) == sent - uploaded.size());

        server->eventsStatus = 500;
        const size_t eventsThatFillTheBuffer = 300;
        for(size_t i = 0; i < eventsThatFillTheBuffer; ++i) {
            const Item item{texts.next(56), {texts.next(56)}, {{"key", texts.next(90)}}, {}};
            REQUIRE(client.manager->sendEvent(item.name, item.tags, {{"key", item.extras.at("key")}}).has_value());
            cached.insert(item);
        }
        client.pass();
        CHECK(client.manager->waitForPendingUploads(1));
        server->eventsStatus = 200;
    }
    CHECK((server->items == uploaded));
    if(cache != Cache::GOOD) cached.clear();
    CHECK(entries(folder.path) == (cache == Cache::OFF ? 0 : 1));
    CHECK(fs::is_directory(cacheDir) == (cache == Cache::GOOD));
    if(cache == Cache::GOOD) CHECK(entries(cacheDir) == cached.size());

    server.change([](Service& s) {
        s.items.clear();
        s.online = true;
        s.rejects = false;
    });
    Client next(server, cacheDir, true);
    next.pass();
    CHECK(next.passUntil([&] { return server->items.size() >= cached.size(); }));
    CHECK(next.passUntilNothingWaits());
    CHECK((server->items == cached));
    if(cache == Cache::GOOD) CHECK(fs::is_empty(cacheDir));
}

TEST_CASE("events are sent while the files of a snap wait, and a wait for the uploads ends when they end or the connection is lost") {
    auto& server = Server::fresh();
    const Folder folder;
    server->holdsFiles = true;
    Client client(server, folder.path, true);
    const auto waitWhileTheServiceAnswers = [&] {
        const auto limit = std::chrono::seconds(20);
        const auto start = std::chrono::steady_clock::now();
        server.change([](Service& s) { s.usageAnswers = NO_LIMIT; });
        const bool finished = client.manager->waitForPendingUploads(std::chrono::milliseconds(limit).count());
        server.change([](Service& s) { s.usageAnswers = s.usageRequests; });
        REQUIRE(std::chrono::steady_clock::now() - start < limit);
        return finished;
    };
    client.send({"snap", {"snap"}, {}, {}}, {{"file", "text/plain", "x"}});
    REQUIRE(client.manager->sendEvent("event").has_value());
    const auto start = std::chrono::steady_clock::now();
    CHECK_FALSE(client.manager->waitForPendingUploads(20));
    CHECK(std::chrono::steady_clock::now() - start >= std::chrono::milliseconds(20));
    client.pass();
    CHECK(server->eventRequests == 1);
    CHECK_FALSE(client.manager->waitForPendingUploads(1));
    server.change([](Service& s) { s.holdsFiles = false; });
    CHECK(waitWhileTheServiceAnswers());
    CHECK(server->items.size() == 2);
    CHECK(server->eventRequests == 2);

    server.change([](Service& s) {
        s.eventsStatus = 500;
        s.online = false;
    });
    REQUIRE(client.manager->sendEvent("event").has_value());
    CHECK_FALSE(waitWhileTheServiceAnswers());
    server.change([](Service& s) {
        s.eventsStatus = 200;
        s.online = true;
    });
    client.pass();
    CHECK(waitWhileTheServiceAnswers());
    CHECK(server->items.size() == 3);
}

TEST_CASE("frames, detections and files on the disk arrive as files of the snap, and a file group refuses a null pointer") {
    auto& server = Server::fresh();
    const Folder folder;
    const std::string annotation = "application/x-protobuf; proto=SnapAnnotation";
    const std::map<std::string, std::string> onDisk = {{"disk.png", "image/png"}, {"disk.txt", "text/plain"}, {"disk.annotation", annotation}};
    const auto frame = frameOf(cv::Mat(48, 64, CV_8UC3, cv::Scalar(30, 90, 150)), dai::ImgFrame::Type::BGR888i);
    const auto frameWithoutData = std::make_shared<dai::ImgFrame>();
    frameWithoutData->setType(dai::ImgFrame::Type::NV12).setSize(4, 4);
    const auto detections = std::make_shared<dai::ImgDetections>(), noUtf8 = std::make_shared<dai::ImgDetections>();
    detections->detections.resize(3);
    noUtf8->detections.resize(1);
    noUtf8->detections[0].labelName = "\xFF";
    const auto jpeg = std::make_shared<dai::EncodedFrame>(), h264 = std::make_shared<dai::EncodedFrame>();
    jpeg->setProfile(dai::EncodedFrame::Profile::JPEG);
    jpeg->setData(std::vector<uint8_t>{'j', 'p', 'g'});
    h264->setProfile(dai::EncodedFrame::Profile::AVC);

    const auto group = std::make_shared<FileGroup>();
    group->addFile("frame", frame);
    group->addFile(std::nullopt, jpeg);
    group->addFile(std::nullopt, detections);
    group->addImageDetectionsPair("pair", jpeg, detections);
    for(const auto& file : onDisk) {
        write(folder.path / file.first, "bytes");
        group->addFile(file.first, folder.path / file.first);
    }
    group->addFile("no such file", folder.path / "missing.png");
    group->addFile("no data", frameWithoutData);
    group->addFile("not JPEG", h264);
    group->addFile("no UTF-8", noUtf8);
    const std::shared_ptr<dai::ImgFrame> noFrame;
    const std::shared_ptr<dai::EncodedFrame> noJpeg;
    const std::shared_ptr<dai::ImgDetections> noDetections;
    CHECK_THROWS_AS(group->addFile("x", noFrame), std::invalid_argument);
    CHECK_THROWS_AS(group->addFile("x", noJpeg), std::invalid_argument);
    CHECK_THROWS_AS(group->addFile("x", noDetections), std::invalid_argument);
    CHECK_THROWS_AS(group->addImageDetectionsPair("x", noFrame, detections), std::invalid_argument);
    CHECK_THROWS_AS(group->addImageDetectionsPair("x", noJpeg, detections), std::invalid_argument);
    CHECK_THROWS_AS(group->addImageDetectionsPair("x", frame, noDetections), std::invalid_argument);
    CHECK_THROWS_AS(group->addImageDetectionsPair("x", jpeg, noDetections), std::invalid_argument);

    Client client(server, folder.path / "cache", true);
    REQUIRE(client.manager->sendSnap("group", group).has_value());
    REQUIRE(client.manager->sendSnap("pair", std::nullopt, frame, detections).has_value());
    REQUIRE(client.manager->sendSnap("frame", "tag", frame).has_value());
    REQUIRE(client.passUntilNothingWaits());

    std::multiset<std::string> tags;
    for(const auto& item : server->items) {
        for(const auto& file : item.files) {
            CAPTURE(item.name, file.tag, file.mime);
            tags.insert(item.name + ": " + file.tag);
            if(onDisk.count(file.tag) == 1) {
                CHECK(file.mime == onDisk.at(file.tag));
                CHECK(file.bytes == "bytes");
            } else if(file.mime == annotation) {
                event::SnapAnnotations annotations;
                CHECK((annotations.ParseFromString(file.bytes) && annotations.detections().detections_size() == 3));
            } else {
                CHECK(file.mime == "image/jpeg");
                if(file.bytes == "jpg") continue;
                const cv::Mat picture = cv::imdecode(std::vector<char>(file.bytes.begin(), file.bytes.end()), cv::IMREAD_COLOR);
                const double roundingOfJpeg = 3;
                CHECK(maxAbs(picture, frame->getCvFrame()) <= roundingOfJpeg);
            }
        }
    }
    CHECK(tags
          == std::multiset<std::string>{"group: frame",
                                        "group: Image",
                                        "group: Detections",
                                        "group: pair",
                                        "group: pair",
                                        "group: disk.png",
                                        "group: disk.txt",
                                        "group: disk.annotation",
                                        "pair: ImageDetection",
                                        "pair: ImageDetection",
                                        "frame: tag"});
}

TEST_CASE("an event or a snap without a name or over a limit of the service is refused") {
    auto& server = Server::fresh();
    server->filesPerGroup = 3;
    const Folder folder;
    Client client(server, folder.path, true);
    auto& manager = *client.manager;
    CHECK(manager.waitForPendingUploads());
    const auto takesSnap = [&](const std::string& name, int files, size_t size) {
        const auto group = std::make_shared<FileGroup>();
        for(int i = 0; i < files; ++i) group->addFile("tag", std::string(size, 'x'), "text/plain");
        return manager.sendSnap(name, group).has_value();
    };
    CHECK(takesSnap("snap", 3, 1));
    CHECK(takesSnap("snap", 1, (1 << 20) - 1));
    CHECK_FALSE(takesSnap("snap", 0, 1));
    CHECK_FALSE(takesSnap("snap", 4, 1));
    CHECK_FALSE(takesSnap("snap", 1, 1 << 20));
    CHECK_FALSE(takesSnap("", 1, 1));

    CHECK(manager.sendEvent("event", {}, {}, {"id 1", "id 2"}));
    const std::string longText(1000, 'x');
    const std::vector<std::string> many(100, "x");
    std::unordered_map<std::string, std::string> manyExtras;
    for(int i = 0; i < 100; ++i) manyExtras[std::to_string(i)] = "x";
    CHECK_FALSE(manager.sendEvent(""));
    CHECK_FALSE(manager.sendEvent("x", {""}));
    CHECK_FALSE(manager.sendEvent("x", {}, {{"", "x"}}));
    CHECK_FALSE(manager.sendEvent(longText));
    CHECK_FALSE(manager.sendEvent("x", {longText}));
    CHECK_FALSE(manager.sendEvent("x", many));
    CHECK_FALSE(manager.sendEvent("x", {}, {{longText, "x"}}));
    CHECK_FALSE(manager.sendEvent("x", {}, {{"x", longText}}));
    CHECK_FALSE(manager.sendEvent("x", {}, manyExtras));
    CHECK_FALSE(manager.sendEvent("x", {}, {}, many));
    CHECK(client.passUntilNothingWaits());
    CHECK(server->items.size() == 3);
    CHECK(server->items.count({"event", {}, {}, {{"id 1", "", ""}, {"id 2", "", ""}}}) == 1);
}

namespace {

const std::vector<std::string> USER_FILES = {"notes.txt", "snapshots/snap.pb", "snap_user/keep.txt", "event_user/snap.pb", "snap_file", "user_snap_1/snap.pb"};
void writeUserFilesAndOldRun(const fs::path& directory) {
    for(const auto& name : USER_FILES) write(directory / name, "x");
    write(directory / "event_old event_1" / "event.pb", eventFile("old event"));
    write(directory / "snap_old snap_1" / "snap.pb", eventFile("old snap"));
    for(const char* name : {"image.txt", "5%.txt", "%4.txt", "%4g.txt", "%g4.txt", "%41%6a.txt"}) write(directory / "snap_old snap_1" / name, "old");
}
size_t userFilesIn(const fs::path& directory) {
    return static_cast<size_t>(std::count_if(USER_FILES.begin(), USER_FILES.end(), [&](const auto& name) { return fs::exists(directory / name); }));
}

}  // namespace

TEST_CASE("the clear of a cache directory removes the data of earlier runs, uploads nothing and keeps all other files") {
    auto& server = Server::fresh();
    const auto seed = seeds(2);
    Rand r(seed);
    const Folder folder;
    const std::vector<std::string> names = {"A", "B", "new"};
    for(const auto* name : {"A", "B"}) writeUserFilesAndOldRun(folder.path / name);
    std::vector<std::string> steps = {"A", "A", "B", "A", "new", "new"};
    if(seed > 0)
        for(auto& name : steps) name = names[static_cast<size_t>(r.integer(0, 2))];

    Client client(server, steps[0], false);
    client.pass();
    CHECK_FALSE(fs::exists(folder.path / steps[0] / "snap_old snap_1"));
    server.change([](Service& s) {
        s.online = false;
        s.eventsStatus = 500;
    });
    const size_t eventsThatFillTheBuffer = 300;
    for(size_t i = 0; i < eventsThatFillTheBuffer; ++i) REQUIRE(client.manager->sendEvent("own").has_value());
    client.pass();
    std::map<std::string, size_t> own = {{steps[0], eventsThatFillTheBuffer}};
    for(size_t step = 0; step < steps.size(); ++step) {
        const auto &name = steps[step], &other = names[static_cast<size_t>(r.integer(0, 2))];
        const auto spelling = std::array<std::string, 3>{name, name + "/", (folder.path / name).string()}[step % 3];
        const bool whileTheSnapWaits = (step + seed) % 2 == 0;
        CAPTURE(step, spelling, whileTheSnapWaits);
        client.send({"own", {"snap"}, {}, {}}, {{"reject", "text/plain", "x"}});
        server->holdsFiles = whileTheSnapWaits;
        if(whileTheSnapWaits) client.pass();
        client.manager->setCacheDir(other);
        client.manager->setCacheDir(spelling);
        if(!whileTheSnapWaits) client.pass();
        server.change([](Service& s) { s.holdsFiles = false; });
        CHECK(soon([&] { return client.manager->waitForPendingUploads(1); }));
        ++own[name];
        for(const auto& each : names) {
            const bool isUsed = own.count(each) == 1, hasUserFiles = each != "new";
            CAPTURE(each);
            CHECK(fs::exists(folder.path / each) == (isUsed || hasUserFiles));
            if(!fs::exists(folder.path / each)) continue;
            const size_t userFiles = hasUserFiles ? USER_FILES.size() : 0, oldEntries = 2;
            CHECK(userFilesIn(folder.path / each) == userFiles);
            CHECK(entries(folder.path / each) == userFiles + (isUsed ? own.at(each) : oldEntries));
        }
    }
    CHECK(server->prepared == std::vector<std::string>(steps.size(), "reject"));
    CHECK(server->items.empty());
}

TEST_CASE("the cached data of an earlier run is uploaded without the files that cannot be read, and all other files stay") {
    auto& server = Server::fresh();
    const Folder folder;
    writeUserFilesAndOldRun(folder.path);
    std::multiset<File> files;
    for(const char* tag : {"image", "5%", "%4", "%4g", "%g4", "Aj"}) files.insert({tag, "text/plain", "old"});
    const auto locked = folder.path / "snap_old snap_1" / "locked.txt";
    write(locked, "old");
    fs::permissions(locked, fs::perms::none);
    const bool thisUserReadsEachFile = std::ifstream(locked).good();
    if(thisUserReadsEachFile) files.insert({"locked", "text/plain", "old"});
    Client client(server, folder.path, true);
    client.pass();
    CHECK(client.passUntilNothingWaits());
    CHECK((server->items == Items{{"old event", {}, {}, {}}, {"old snap", {}, {}, files}}));
    CHECK(entries(folder.path) == USER_FILES.size());
    CHECK(userFilesIn(folder.path) == USER_FILES.size());
}

TEST_CASE("a cached snap goes back to the cache each time that the service refuses it") {
    auto& server = Server::fresh();
    const Folder folder;
    write(folder.path / "snap_1" / "snap.pb", eventFile("old snap"));
    write(folder.path / "snap_1" / "reject.txt", "x");
    Client client(server, folder.path, true);
    for(size_t times = 1; times <= 3; ++times) {
        client.pass();
        CHECK(soon([&] { return client.manager->waitForPendingUploads(1); }));
        CHECK(server->prepared.size() == times);
        CHECK(entries(folder.path) == 1);
    }
    server->rejects = false;
    CHECK(client.passUntil([&] { return server->items.size() == 1; }));
    CHECK((server->items == Items{{"old snap", {}, {}, {{"reject", "text/plain", "x"}}}}));
}

TEST_CASE("a step that fails gives its status, and the snap is cached or dropped") {
    struct Row {
        std::string step;
        int failures;
        bool cache;
        Status status;
        size_t cached;
    };
    const auto row = GENERATE(values<Row>({{"prepare", 2, true, Status::SUCCESS, 0},
                                           {"prepare", 3, true, Status::FILE_BATCH_PREPARATION_FAILED, 2},
                                           {"prepare", 3, false, Status::FILE_BATCH_PREPARATION_FAILED, 0},
                                           {"put", 2, true, Status::SUCCESS, 0},
                                           {"put", 6, false, Status::FILE_UPLOAD_FAILED, 0},
                                           {"event", 300, true, Status::SEND_EVENT_FAILED, 300},
                                           {"event", 300, false, Status::SEND_EVENT_FAILED, 0},
                                           {"refuse", 0, true, Status::EVENT_REJECTED, 0},
                                           {"reject", 0, true, Status::GROUP_CONTAINS_REJECTED_FILES, 2},
                                           {"extra group", 0, true, Status::SUCCESS, 0}}));
    CAPTURE(row.step, row.failures, row.cache);
    auto& server = Server::fresh();
    server.change([&](Service& s) {
        s.prepareFailures = row.step == "prepare" ? row.failures : 0;
        s.putFailures = row.step == "put" ? row.failures : 0;
        s.eventsStatus = row.step == "event" ? 500 : 200;
        s.extraGroup = row.step == "extra group";
        s.groupsPerBatch = 2;
        s.online = false;
    });
    const Folder folder;
    Client client(server, folder.path, true, row.cache);
    const auto group = std::make_shared<FileGroup>();
    group->addFile(row.step, "x", "text/plain");
    REQUIRE(client.manager->sendSnap(row.step, group).has_value());
    client.send({row.step, {"snap"}, {{"key", "value"}}, {}}, {{row.step, "text/plain", "x"}});
    for(int i = 2; i < row.failures && row.step == "event"; ++i) REQUIRE(client.manager->sendEvent("event").has_value());
    CHECK(client.passUntilNothingWaits());
    CHECK(client.results == std::multiset<Status>{row.status});
    CHECK(entries(folder.path) == row.cached);
    if(row.step == "put") CHECK(server->puts == (row.failures == 2 ? 4 : 6));
}

TEST_CASE("a manager takes no data before the service answers, and it can end while an answer does not end") {
    auto& server = Server::fresh();
    server.change([](Service& s) {
        s.answersWithoutEnd = true;
        s.key = "key";
    });
    const auto group = std::make_shared<FileGroup>();
    group->addFile("file", "x", "text/plain");
    const Folder folder;
    EventsManager manager("key", true);
    manager.setCacheDir(folder.path.string());
    server.waitUntil([](const Service& s) { return s.usageRequests == 1; });
    CHECK_FALSE(manager.sendEvent("event"));
    CHECK_FALSE(manager.sendSnap("snap", group));
    server.change([](Service& s) { s.usageAnswers = NO_LIMIT; });
    server.waitUntil([](const Service& s) { return s.usageRequests == 2; });
    CHECK(manager.sendEvent("event"));
    CHECK(manager.sendSnap("snap", group));
}

TEST_CASE("one pass takes from the cache and from the new events what the service allows in one request, and data that comes after the clear stays") {
    const bool uploadCached = GENERATE(true, false);
    auto& server = Server::fresh();
    server.change([](Service& s) {
        s.groupsPerBatch = 2;
        s.eventsPerRequest = 3;
        s.holdsFiles = true;
    });
    const Folder folder;
    const auto fill = [&] {
        for(int i = 0; i < 8; ++i) write(folder.path / ("event_" + std::to_string(i)) / "event.pb", eventFile("old event"));
        for(int i = 0; i < 5; ++i) write(folder.path / ("snap_" + std::to_string(i)) / "snap.pb", eventFile("old snap"));
    };
    fill();
    Client client(server, folder.path, uploadCached, false);
    if(!uploadCached) {
        CHECK(entries(folder.path) == 0);
        fill();
    }
    client.pass();
    CHECK(entries(folder.path) == 13 - 2 - 3);
    for(int i = 0; i < 5; ++i) REQUIRE(client.manager->sendEvent("new event").has_value());
    client.pass();
    CHECK(server->items.count({"new event", {}, {}, {}}) == 3);
}

TEST_CASE("a manager uses the key of its constructor, or the key of the environment") {
    auto& server = Server::fresh();
    server.change([](Service& s) {
        s.key = "";
        s.online = false;
        s.usageRequests = 1;
        s.usageAnswers = NO_LIMIT;
    });
    const EventsManager literal("literal"), literalAndFlag("literal and flag", true), text(std::string("text")), environment;
    for(const auto* key : {"literal", "literal and flag", "text", "key of the environment"})
        server.waitUntil([&](const Service& s) { return s.keys.count(std::string("Bearer ") + key) == 1; });
}
