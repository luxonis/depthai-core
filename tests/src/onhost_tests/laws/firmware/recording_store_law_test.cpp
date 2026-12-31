#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <set>

#include "../../../helpers/law_test.hpp"
#include "utilities/RecordingStoreDevice.hpp"

namespace {

namespace fs = std::filesystem;
using Store = dai::gate::RecordingStoreDevice;
using Bytes = std::vector<uint8_t>;

struct Folder {
    fs::path path = fs::weakly_canonical(fs::temp_directory_path()) / ("recording_store_" + std::to_string(std::random_device{}()));
    Folder() {
        fs::create_directories(path);
    }
    ~Folder() {
        fs::remove_all(path);
    }
};

void write(const fs::path& file, const Bytes& bytes) {
    std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}

struct Recording {
    int pipeline = 0;
    std::map<std::string, bool> streamsComplete;
    std::set<std::string> openStreams;
    int readers = 0;
    std::map<std::string, Bytes> files;
    int64_t created = 0;

    bool inUse() const {
        return !openStreams.empty() || readers > 0;
    }
};

int64_t nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

template <typename Call>
void expect(bool allowed, Call call) {
    if(allowed) {
        REQUIRE_NOTHROW(call());
    } else {
        REQUIRE_THROWS_AS(call(), std::runtime_error);
    }
}

}  // namespace

TEST_CASE("The camera keeps each recording until it is deleted, and never reads or deletes one that is in use") {
    enum { START, FINISH, RELEASE, READ, STOP_READING, FILES, DOWNLOAD, DELETE, LIST, RESTART, STEPS };
    Rand r(seeds(6));
    const Folder folder;
    const fs::path root = folder.path / "recordings";
    std::optional<Store> store(root);
    std::map<std::string, Recording> model;
    const std::array<int, 2> pipelines{};
    const int64_t begin = nowMs();
    std::map<int, std::array<int, 2>> outcomes;

    const std::vector<int> firstActions{
        START, START, FILES, DOWNLOAD, DELETE, READ, FINISH, RELEASE, FILES, DOWNLOAD, READ, DELETE, FILES, STOP_READING, DELETE, READ};
    for(size_t step = 0; step < 600; ++step) {
        const bool drawn = step >= firstActions.size();
        const int action = !drawn ? firstActions[step] : r.integer(0, r.integer(0, 9) ? STEPS - 2 : STEPS - 1);
        const std::string name = std::array<const char*, 3>{"a", "b.1", "c-2_x"}[drawn ? r.integer(0, 2) : 0];
        const std::string stream = std::array<const char*, 3>{"cam", "left", "imu"}[drawn ? r.integer(0, 2) : 0];
        CAPTURE(step, action, name, stream);
        const auto found = model.find(name);
        const bool exists = found != model.end(), free = exists && !found->second.inUse();
        bool allowed = free;
        switch(action) {
            case START: {
                const int pipeline = drawn ? r.integer(0, 1) : 0, count = drawn ? r.integer(0, 2) : 2;
                const bool joins = exists && !found->second.openStreams.empty() && found->second.pipeline == pipeline;
                allowed = !exists || (joins && !found->second.streamsComplete.count(stream));
                fs::path path;
                expect(allowed, [&] { path = store->reserve(name, stream, &pipelines[pipeline]); });
                if(!allowed) break;
                CHECK(path == root / name);
                auto& recording = model[name];
                recording.pipeline = pipeline;
                recording.streamsComplete[stream] = false;
                recording.openStreams.insert(stream);
                std::vector<std::string> files;
                for(int i = 0; i < count; ++i) files.push_back(stream + std::to_string(i) + ".mcap");
                REQUIRE_NOTHROW(store->claimFiles(name, files));
                if(!files.empty()) CHECK_THROWS_AS(store->claimFiles(name, files), std::runtime_error);
                for(const auto& file : files) {
                    Bytes bytes(r.integer(0, 3000));
                    for(auto& b : bytes) b = static_cast<uint8_t>(r.integer(0, 255));
                    write(path / file, recording.files[file] = bytes);
                }
                break;
            }
            case FINISH:
                allowed = exists && found->second.openStreams.count(stream);
                if(!allowed) break;
                store->finish(name, stream);
                found->second.streamsComplete[stream] = true;
                break;
            case RELEASE:
                allowed = exists && found->second.openStreams.erase(stream);
                store->release(name, stream);
                break;
            case READ: {
                std::string reader;
                allowed = exists && found->second.openStreams.empty();
                expect(allowed, [&] { reader = store->acquireReader(root / name / "cam0.mcap"); });
                if(!allowed) break;
                CHECK(reader == name);
                ++found->second.readers;
                break;
            }
            case STOP_READING:
                allowed = exists && found->second.readers > 0;
                if(!allowed) break;
                store->releaseReader(name);
                --found->second.readers;
                break;
            case FILES: {
                std::vector<Store::File> expected, listed;
                if(exists) {
                    for(const auto& [file, bytes] : found->second.files) expected.emplace_back(file, bytes.size());
                }
                expect(allowed, [&] { listed = store->listFiles(name); });
                if(allowed) CHECK(listed == expected);
                break;
            }
            case DOWNLOAD: {
                const size_t length = r.integer(1, 900);
                if(!free) {
                    expect(false, [&] { store->readChunk(name, "cam0.mcap", 0, length); });
                    break;
                }
                allowed = !found->second.files.empty();
                for(const auto& [file, bytes] : found->second.files) {
                    Bytes received;
                    do {
                        const auto chunk = store->readChunk(name, file, received.size(), length);
                        REQUIRE(chunk.size() == std::min(length, bytes.size() - received.size()));
                        received.insert(received.end(), chunk.begin(), chunk.end());
                    } while(received.size() < bytes.size());
                    CHECK(received == bytes);
                    CHECK_THROWS_AS(store->readChunk(name, file, bytes.size() + 1, 1), std::invalid_argument);
                }
                break;
            }
            case DELETE:
                expect(allowed, [&] { store->remove(name); });
                if(allowed) model.erase(found);
                break;
            case RESTART:
                allowed = true;
                store.emplace(root);
                for(auto& [_, recording] : model) {
                    recording.openStreams.clear();
                    recording.readers = 0;
                }
                break;
            default:
                allowed = true;
        }
        ++outcomes[action][allowed];

        const auto rows = store->list();
        REQUIRE(rows.size() == model.size());
        auto row = rows.begin();
        for(auto& [expected, recording] : model) {
            const auto& [listed, size, created, complete, path] = *row++;
            CHECK(listed == expected);
            size_t bytes = 0;
            for(const auto& file : recording.files) bytes += file.second.size();
            CHECK(size == bytes);
            CHECK(created >= begin);
            CHECK(created <= nowMs());
            CHECK((recording.created == 0 || created == recording.created));
            recording.created = created;
            CHECK(complete == std::all_of(recording.streamsComplete.begin(), recording.streamsComplete.end(), [](const auto& s) { return s.second; }));
            CHECK(path == (root / expected).generic_string());
        }
    }
    for(const int action : {START, READ, FILES, DOWNLOAD, DELETE}) {
        CAPTURE(action);
        CHECK(outcomes[action][false] > 0);
        CHECK(outcomes[action][true] > 0);
    }
}

TEST_CASE("No recording name, file name or link reaches a file outside of the recording") {
    const Folder folder;
    const fs::path root = folder.path / "recordings", secret = folder.path / "secret";
    fs::create_directories(secret);
    write(secret / "key", {1, 2, 3});
    Store store(root);
    write(store.reserve("a", "cam", nullptr) / "cam0.mcap", {4, 5, 6});
    store.finish("a", "cam");
    store.release("a", "cam");

    for(const std::string name : {"", ".", "..", "../secret", "a/../../secret", "/tmp", "a b", "a\n", "a\\b"}) {
        CAPTURE(name);
        CHECK_THROWS_AS(store.reserve(name, "cam", nullptr), std::invalid_argument);
        CHECK_THROWS_AS(store.reserve("new", name, nullptr), std::invalid_argument);
        CHECK_THROWS_AS(store.listFiles(name), std::invalid_argument);
        CHECK_THROWS_AS(store.readChunk(name, "key", 0, 3), std::invalid_argument);
        CHECK_THROWS_AS(store.remove(name), std::invalid_argument);
    }
    for(const std::string file : {"", ".", "..", "../../secret/key", "cam0.mcap/../../../secret/key", ".recording.json"}) {
        CAPTURE(file);
        CHECK_THROWS_AS(store.readChunk("a", file, 0, 3), std::invalid_argument);
    }
    CHECK_THROWS_AS(store.readChunk("a", (secret / "key").string(), 0, 3), std::invalid_argument);
    CHECK(store.acquireReader(secret / "key").empty());
    CHECK(store.acquireReader(root).empty());

    fs::create_directory_symlink(secret, root / "link");
    CHECK(store.list().size() == 1);
    CHECK_THROWS_AS(store.listFiles("link"), std::runtime_error);
    CHECK_THROWS_AS(store.readChunk("link", "key", 0, 3), std::runtime_error);
    CHECK_THROWS_AS(store.remove("link"), std::runtime_error);
    fs::create_symlink(secret / "key", root / "a" / "cam1.mcap");
    CHECK_THROWS_AS(store.readChunk("a", "cam1.mcap", 0, 3), std::runtime_error);
    CHECK_THROWS_AS(store.listFiles("a"), std::runtime_error);

    store.remove("a");
    CHECK_FALSE(fs::exists(root / "a"));
    CHECK(fs::file_size(secret / "key") == 3);
}
