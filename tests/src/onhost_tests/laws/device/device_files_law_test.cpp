#include "../../../helpers/fake_helpers.hpp"
#include "device/DeviceReplayCache.hpp"
using Bytes = std::vector<uint8_t>;
namespace fs = std::filesystem;

struct TemporaryFolder {
    fs::path path = fs::temp_directory_path() / ("device_files_law_" + std::to_string(std::random_device{}()));
    ~TemporaryFolder() {
        fs::remove_all(path);
    }
};
static std::map<std::string, Bytes> filesIn(const fs::path& folder) {
    std::map<std::string, Bytes> found;
    for(const auto& f : fs::recursive_directory_iterator(folder)) {
        if(!f.is_regular_file()) continue;
        std::ifstream in(f.path(), std::ios::binary);
        found[fs::relative(f.path(), folder).generic_string()] = Bytes(std::istreambuf_iterator<char>(in), {});
    }
    return found;
}

TEST_CASE("a downloaded recording has the same files, and an error leaves nothing behind") {
    constexpr size_t MB = 1 << 20;
    FakeCamera camera;
    dai::Device device(camera.info());
    Rand r(1);
    std::map<std::string, Bytes> store;
    enum { GOOD, BROKEN, NOTHING, TOO_MUCH, OTHER_SIZE } reply = GOOD;
    camera.on("recordStoreListFiles", Json::array());
    camera.on("recordStoreListFiles", [&](const Json& args) {
        if(args != Json::array({"day-1"})) throw std::runtime_error("no such recording");
        Json rows = Json::array();
        for(const auto& [name, data] : store) rows.push_back(Json::array({name, data.size()}));
        return rows;
    });
    camera.on("recordStoreReadChunkStream", Json(0));
    camera.on("recordStoreReadChunkStream", [&](const Json& a) {  // name, file, offset, length, stream
        const auto& data = store.at(a.at(1));
        const size_t offset = a.at(2), length = a.at(3);
        if(offset + length > data.size() || length > MB) throw std::runtime_error("past the end");
        size_t count = reply == NOTHING ? 0 : length - (offset % 3 == 0 && length > 1 ? 1 : 0);  // The camera may send less
        for(size_t at = 0; at < count;) {
            const size_t part = std::min(count - at, static_cast<size_t>(r.integer(1, static_cast<int>(MB))));
            const auto from = data.begin() + offset + at;
            camera.send(a.at(4), Bytes(from, from + part));
            at += part;
            if(at > count / 2 && reply == BROKEN) throw std::runtime_error("disk error");
        }
        if(reply == TOO_MUCH) return Json(length + 1);
        if(reply == OTHER_SIZE) return Json(count - 1);
        return Json(count);
    });
    const TemporaryFolder folder;
    for(int n = 0; n < 4; ++n) {
        store.clear();
        for(int k = n; k > 0; --k) store["folder/" + std::to_string(k) + ".mcap"] = bytes(r, static_cast<size_t>(r.integer(1, static_cast<int>(2 * MB))));
        if(n) store["empty"] = {};
        if(n == 1) store["exact.bin"] = bytes(r, MB);
        const auto to = folder.path / std::to_string(n);
        for(auto bad : {BROKEN, NOTHING, TOO_MUCH, OTHER_SIZE}) {
            if(n == 0 || n == 3) continue;
            CAPTURE(int(bad));
            reply = bad;
            CHECK_THROWS(device.downloadRecording("day-1", to));
            CHECK_FALSE(fs::exists(to / "day-1"));
        }
        reply = GOOD;
        device.downloadRecording("day-1", to);
        CHECK((filesIn(to / "day-1") == store));
        CHECK_THROWS(device.downloadRecording("day-1", to));  // It is there
        CHECK((filesIn(to / "day-1") == store));
    }
    for(auto path : {"../x", "/x", "a/../../x"}) {
        store = {{path, Bytes(5)}};
        CHECK_THROWS(device.downloadRecording("day-1", folder.path / "bad"));
        CHECK(filesIn(folder.path / "bad").empty());
    }
    for(auto name : {"", "..", "a/b"}) CHECK_THROWS_AS(device.downloadRecording(name, folder.path / "bad"), std::invalid_argument);
    CHECK_THROWS_WITH(device.downloadRecording("day-2", folder.path / "bad"), Catch::Matchers::ContainsSubstring("no such recording"));
}

TEST_CASE("the replay cache of the camera gets the bytes and the names of the host, also after an error") {
    using Cache = dai::DeviceReplayCache;
    FakeCamera camera;
    dai::Device device(camera.info());
    Rand r(2);
    std::map<std::string, Bytes> cache;
    bool broken = false;
    camera.on("replayCacheWriteStream", [&](const Json& a) {  // hash, file, offset, size, stream
        Bytes all;
        while(all.size() < a.at(3)) {
            const auto part = *camera.receive(a.at(4));
            all.insert(all.end(), part.begin(), part.end());
        }
        if(broken) throw std::runtime_error("disk is full");
        auto& file = cache[a.at(0).get<std::string>() + "/" + a.at(1).get<std::string>()];
        file.resize(std::max(file.size(), a.at(2).get<size_t>() + all.size()));
        std::copy(all.begin(), all.end(), file.begin() + a.at(2).get<std::ptrdiff_t>());
        return Json();
    });
    std::map<std::string, Bytes> model;
    for(int n = 0; n < 12; ++n) {
        const auto name = "f" + std::to_string(r.integer(0, 2));
        const size_t offset = static_cast<size_t>(r.integer(0, 1000));
        const auto data = bytes(r, n == 0 ? (5 << 20) + 1 : static_cast<size_t>(r.integer(1, 100000)));
        broken = n % 5 == 4;
        if(broken) CHECK_THROWS_WITH(Cache::write(device, "h1", name, offset, data), Catch::Matchers::ContainsSubstring("disk is full"));
        if(broken) continue;
        Cache::write(device, "h1", name, offset, data);
        auto& file = model["h1/" + name];
        file.resize(std::max(file.size(), offset + data.size()));
        std::copy(data.begin(), data.end(), file.begin() + static_cast<std::ptrdiff_t>(offset));
        CHECK((cache == model));
    }
    const auto writes = camera.calls("replayCacheWriteStream").size();
    Cache::write(device, "h1", "f", 0, {});
    CHECK(camera.calls("replayCacheWriteStream").size() == writes);

    const std::tuple<bool, std::string, uint64_t> answer = {true, "/data/key", 77};
    for(auto call : {"replayCachePrepareFile", "replayCacheBeginDirectory"}) camera.on(call, answer);
    for(auto call : {"replayCacheCommit", "replayCacheAbort", "replayCacheRelease"}) camera.on(call, Json());
    camera.on("replayCacheSourceSize", Json::array({1920, 1080, 29.97}));
    CHECK(Cache::prepareFile(device, "h2", 1ull << 40) == answer);
    CHECK(camera.lastArgs("replayCachePrepareFile") == Json::array({"h2", 1ull << 40}));
    CHECK(Cache::beginDirectory(device, "h3", {{"a", 1}, {"b", 2}}) == answer);
    CHECK(camera.lastArgs("replayCacheBeginDirectory") == Json::array({"h3", Json{{"a", 1}, {"b", 2}}}));
    Cache::commit(device, "h2");
    CHECK(camera.lastArgs("replayCacheCommit") == Json::array({"h2"}));
    Cache::abort(device, "h3");
    CHECK(camera.lastArgs("replayCacheAbort") == Json::array({"h3"}));
    CHECK(Cache::sourceSize(device, "/data/x") == std::tuple<int, int, double>(1920, 1080, 29.97));
    Cache::release(device, {"k1", "k2", "k3"});
    std::vector<std::string> released;
    for(const auto& c : camera.calls("replayCacheRelease"))
        for(const auto& k : c.args.at(0)) released.push_back(k);
    CHECK(released == std::vector<std::string>{"k1", "k2", "k3"});

    FakeCamera rvc2(X_LINK_MYRIAD_X);
    dai::Device old(rvc2.info());
    CHECK_THROWS(old.listRecordings());
    CHECK_THROWS(old.getReplayCacheInfo());
    CHECK_THROWS(old.downloadRecording("day-1", "/tmp"));
    CHECK_FALSE(old.hasGPU());
    CHECK(old.getOSVersion().empty());
}

TEST_CASE("the configuration of the host decides what the device does at the start") {
    FakeCamera rvc2(X_LINK_MYRIAD_X), rvc4;
    dai::DeviceBase::Config config;
    config.logLevel = dai::LogLevel::CRITICAL;
    config.outputLogLevel = dai::LogLevel::ERR;
    config.dangerousIrPowerOverride = true;
    CHECK_THROWS_AS(dai::Device(config, rvc4.info()), std::invalid_argument);
    rvc2.on("enableDangerousIrPowerOverride", Json());
    dai::Device device(config, rvc2.info());
    CHECK(rvc2.calls("enableDangerousIrPowerOverride").size() == 1);
    CHECK(rvc2.lastArgs("setLogLevel") == Json::array({dai::LogLevel::CRITICAL}));
    CHECK(device.getLogOutputLevel() == dai::LogLevel::ERR);
    CHECK(rvc2.lastArgs("setSystemInformationLoggingRate") == Json::array({1.0f}));
    CHECK(rvc2.lastArgs("setTimesync") == Json::array({5000, 10, true}));
    CHECK(rvc2.lastArgs("enableCrashDump") == Json::array({true}));
    CHECK(rvc2.calls("onInit").size() == 1);
    device.close();
    config.dangerousIrPowerOverride = false;
    dai::Device other(config, rvc2.info());
    CHECK(rvc2.calls("enableDangerousIrPowerOverride").size() == 1);
}
