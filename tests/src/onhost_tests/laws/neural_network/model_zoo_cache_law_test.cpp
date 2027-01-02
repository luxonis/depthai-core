#include <unistd.h>

#include <bitset>
#include <regex>

#include "../../../helpers/fake_helpers.hpp"
#include "model_server.hpp"
using Catch::Matchers::ContainsSubstring;
using Description = dai::NNModelDescription;

namespace {
Description describe(const std::string& slug, const std::string& name = "") {
    Description d;
    d.model = slug, d.platform = "RVC4", d.snpeVersion = "2.32", d.globalMetadataEntryName = name;
    return d;
}
std::string contentOf(const fs::path& path) {
    std::ifstream file(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(file), {}};
}
struct Printed {
    std::ostringstream text;
    std::streambuf* const old = std::cout.rdbuf(text.rdbuf());
    ~Printed() {
        std::cout.rdbuf(old);
    }
};
}  // namespace

TEST_CASE("the model zoo gives the current model of the server, and the cached one without a download when nothing changed") {
    ModelServer hub;
    Rand r(seeds(2));
    std::map<std::string, std::pair<int, std::string>> cached;
    std::map<std::string, fs::path> folders;
    int version = 0, downloads = 0, requests = 0, hits = 0, offlineHits = 0, updates = 0, offlineErrors = 0, goneErrors = 0;
    const auto release = [&](const std::string& slug) {
        ++version;
        hub.versionAndContent[slug] = {version, slug + std::string(static_cast<size_t>(r.integer(1, 5000)), 'm') + std::to_string(version)};
    };
    for(const auto* slug : {"a", "b", "c"}) release(slug);
    for(int step = 0; step < 80; ++step) {
        const bool random = step > 5;
        const std::string slug(1, static_cast<char>('a' + (random ? r.integer(0, 2) : 0)));
        if(random ? r.integer(0, 3) == 0 : step == 2) release(slug);
        hub.online = step % 4 != 0;
        const bool useCached = step % 5 != 0;
        if(random && cached.count(slug) != 0 && r.integer(0, 9) == 0) {
            fs::remove(folders[slug] / "metadata.yaml");
            cached.erase(slug);
        }
        const bool inCache = cached.count(slug) != 0;
        const bool hit = useCached && inCache && (!hub.online || cached[slug].first == hub.versionAndContent[slug].first);
        hub.noFiles = hub.online && !hit && (random ? r.integer(0, 4) == 0 : step == 5);
        const std::string error = !hub.online && !hit ? "No internet connection" : hub.noFiles ? "the file is gone" : "";
        CAPTURE(step, slug, hub.online.load(), useCached, error);
        requests += hub.online, downloads += hub.online && !hit;
        if(!error.empty()) {
            CHECK_THROWS_WITH(dai::getModelFromZoo(describe(slug), useCached, hub.folder), ContainsSubstring(error));
            ++(hub.noFiles ? goneErrors : offlineErrors);
            if(!fs::exists(folders[slug] / "metadata.yaml")) cached.erase(slug);
        } else {
            hits += hit && hub.online, offlineHits += hit && !hub.online, updates += inCache && useCached && !hit;
            if(!hit) cached[slug] = hub.versionAndContent[slug];
            const auto path = dai::getModelFromZoo(describe(slug), useCached, hub.folder);
            if(folders[slug].empty()) folders[slug] = path.parent_path();
            CHECK(path.parent_path() == folders[slug]);
            CHECK(path.is_absolute());
            CHECK(path.filename() == slug + ".tar.xz");
            CHECK(contentOf(path) == cached[slug].second);
        }
        CHECK(hub.downloads == downloads);
        CHECK(hub.requests == requests);
    }
    CHECK(std::min({hits, offlineHits, updates, offlineErrors, goneErrors}) > 0);
}

TEST_CASE("an answer of the hub without a model is an error with the text of the answer") {
    ModelServer hub;
    for(const auto& [status, text] : {std::pair(500, "the hub is broken"), {200, R"({"hash": "h"})"}, {200, R"({"download_links": []})"}}) {
        hub.failure = {status, text};
        CHECK_THROWS_WITH(dai::getModelFromZoo(describe("m"), true, hub.folder), ContainsSubstring(text));
    }
    CHECK(hub.downloads == 0);
}

TEST_CASE("each field of a model description has its own place in the cache, and the hub gets the key of the call") {
    ModelServer hub;
    hub.versionAndContent["m"] = {1, "content"};
    std::set<fs::path> paths{dai::getModelFromZoo(describe("m"), true, hub.folder)};
    CHECK(hub.authorization.empty());
    for(const auto field : {&Description::platform,
                            &Description::optimizationLevel,
                            &Description::compressionLevel,
                            &Description::snpeVersion,
                            &Description::modelPrecisionType}) {
        auto d = describe("m");
        d.*field = "other";
        const auto key = std::to_string(paths.size());
        const auto path = dai::getModelFromZoo(d, true, hub.folder, key);
        CHECK(hub.authorization == "Bearer " + key);
        CHECK(Description::fromYamlFile(path.parent_path() / "model.yaml").toString() == d.toString());
        paths.insert(path);
    }
    CHECK(paths.size() == 6);
    Description onlyModel, onlyPlatform;
    onlyModel.model = "m", onlyPlatform.platform = "RVC4";
    for(const auto& d : {onlyModel, onlyPlatform}) CHECK_THROWS_WITH(dai::getModelFromZoo(d, true, hub.folder), ContainsSubstring("Invalid model description"));
}

TEST_CASE("the file metadata.yaml of the cache lists the named models that are in the cache, and only they change it") {
    ModelServer hub;
    hub.versionAndContent = {{"unnamed", {1, "content"}}, {"m", {1, "content"}}, {"n", {2, "content"}}};
    const auto list = hub.folder / "metadata.yaml";
    std::ofstream(list) << "# text of the user\n";
    for(const bool useCached : {true, false}) dai::getModelFromZoo(describe("unnamed"), useCached, hub.folder);
    CHECK(contentOf(list) == "# text of the user\n");
    fs::remove(list);
    const auto named = describe("m", "m.yaml"), other = describe("n", "n.yaml");
    for(const auto& d : {named, other}) dai::getModelFromZoo(d, true, hub.folder);
    CHECK_THAT(contentOf(list), ContainsSubstring("m.yaml") && ContainsSubstring("hash: h1") && ContainsSubstring("n.yaml") && ContainsSubstring("hash: h2"));
    hub.versionAndContent["m"].first = 3;
    const auto model = dai::getModelFromZoo(named, true, hub.folder);
    CHECK_THAT(contentOf(list), ContainsSubstring("hash: h3") && !ContainsSubstring("hash: h1") && ContainsSubstring("hash: h2"));
    hub.noFiles = true;
    CHECK_THROWS(dai::getModelFromZoo(named, false, hub.folder));
    CHECK((contentOf(list).find("m.yaml") != std::string::npos) == fs::exists(model));
    CHECK_THAT(contentOf(list), ContainsSubstring("n.yaml") && ContainsSubstring("hash: h2"));
}

TEST_CASE("without a folder in the call the model is in the default cache folder") {
    ModelServer hub;
    hub.versionAndContent["m"] = {1, "content"};
    dai::modelzoo::setDefaultCachePath(hub.folder / "cache");
    const auto path = dai::getModelFromZoo(describe("m"));
    CHECK(contentOf(path) == "content");
    CHECK(path.parent_path().parent_path() == hub.folder / "cache");
    dai::modelzoo::setDefaultCachePath("");
    CHECK_THROWS_WITH(dai::getModelFromZoo(describe("m")), ContainsSubstring("Cache directory is not set"));
}

TEST_CASE("a cache folder without permissions, for a user who is not root", "[.]") {
    constexpr uid_t NOBODY = 65534;
    if(::geteuid() == 0) REQUIRE(::setuid(NOBODY) == 0);
    ModelServer hub;
    hub.versionAndContent["m"] = {1, "content"};
    const auto cache = hub.folder / "cache", file = dai::getModelFromZoo(describe("m"), true, cache);
    hub.versionAndContent["m"] = {2, "new content"};
    fs::permissions(cache, fs::perms(0500));
    CHECK(dai::getModelFromZoo(describe("m"), true, cache) == file);
    CHECK(contentOf(file) == "content");
    CHECK_THROWS_WITH(dai::getModelFromZoo(describe("n"), true, cache), ContainsSubstring("check the cache directory permissions"));
    CHECK(hub.requests == 1);
    fs::permissions(cache, fs::perms(0300));
    CHECK_THROWS_WITH(dai::getModelFromZoo(describe("m"), true, cache), ContainsSubstring("is not readable"));
    fs::permissions(cache, fs::perms(0700));
    CHECK_THROWS_WITH(dai::getModelFromZoo(describe("m"), true, file / "folder"), ContainsSubstring("Failed to create cache directory"));
}

TEST_CASE("a cache folder without the permission to write gives the models that it has, without a request") {
    inNewProcesses({{"a cache folder without permissions, for a user who is not root", {""}}});
}

TEST_CASE("the progress of a download is JSON lines or text or nothing, it only grows and it ends with the complete size") {
    ModelServer hub;
    constexpr double SIZE = 4 << 20;
    hub.versionAndContent["m"] = {1, std::string(static_cast<size_t>(SIZE), 'm')};
    const auto print = [&](const std::string& format, const std::string& name) {
        const Printed printed;
        dai::getModelFromZoo(describe("m", name), false, hub.folder, "", format);
        return printed.text.str();
    };
    std::istringstream lines(print("json", "file.yaml"));
    std::vector<double> now{0};
    for(std::string line; std::getline(lines, line);) {
        now.push_back(Json::parse(line).at("download_now"));
        CHECK(Json::parse(line) == Json{{"download_total", SIZE}, {"download_now", now.back()}, {"model_name", "file.yaml"}, {"log_type", "download"}});
    }
    CHECK(std::is_sorted(now.begin(), now.end()));
    CHECK(now.back() == SIZE);

    const auto text = print("pretty", "");
    const std::regex numbers("([0-9.]+)% ([0-9.]+)/([0-9.]+) MB");
    std::vector<double> percent{0};
    for(auto i = std::sregex_iterator(text.begin(), text.end(), numbers); i != std::sregex_iterator(); ++i) {
        percent.push_back(std::stod((*i)[1]));
        CHECK(std::stod((*i)[3]) == 4);
        CHECK_THAT(std::stod((*i)[2]) / 4 * 100, WithinAbs(percent.back(), 0.0135));
    }
    CHECK(std::is_sorted(percent.begin(), percent.end()));
    CHECK(percent.back() == 100);
    CHECK(print("none", "").empty());
    CHECK_THROWS_WITH(print("xml", ""), ContainsSubstring("Invalid format: xml"));
}

TEST_CASE("downloadModelsFromZoo loads the model of each YAML file in a folder, and it is true or it gives one error for each file that fails") {
    const int failing = GENERATE(0, 2, 5);
    const std::array<std::string, 5> names{"one.yaml", "sub/two.yml", "3d.yaml", "4.yaml", "sub/5.yaml"};
    ModelServer hub;
    const auto models = hub.folder / "models", cache = hub.folder / "cache";
    fs::create_directories(models / "sub");
    std::ofstream(models / "readme.txt") << "no model";
    for(int k = 0; k < 5; ++k) {
        auto d = describe("m" + std::to_string(k));
        hub.versionAndContent[d.model] = {1, d.model};
        if(k < failing) (k % 2 ? d.platform : d.model) = "";
        d.saveToYamlFile(models / names[k]);
    }
    const Printed printed;
    CHECK(dai::downloadModelsFromZoo(models, cache, "", "json") == (failing == 0));
    CHECK(hub.downloads == 5 - failing);
    std::istringstream lines(printed.text.str());
    std::set<std::string> errors;
    for(std::string line; std::getline(lines, line);) {
        const auto j = Json::parse(line);
        if(j.at("log_type") == "error") CHECK(errors.insert(j.at("model_name")).second);
    }
    CHECK(errors == std::set<std::string>(names.begin(), names.begin() + failing));
    CHECK_THROWS_WITH(dai::downloadModelsFromZoo(hub.folder / "nothing", cache), ContainsSubstring("does not exist"));
}

TEST_CASE("the name of a model gives its YAML file: a path as it is, else the file in the folder of the models, .yaml before .yml") {
    ModelServer hub;
    const auto write = [&](const std::string& folder, const std::string& file) {
        fs::create_directories(hub.folder / folder);
        std::ofstream(hub.folder / folder / file) << "model: " << folder << "/" << file;
    };
    for(const std::string folder : {"argument", "environment", "default"})
        for(const std::string file : {"one.yaml", "2.yml", "both.yml", "both.yaml"}) write(folder, file);
    write("work", "one.yaml");
    const auto old = fs::current_path();
    fs::current_path(hub.folder / "work");
    dai::modelzoo::setDefaultModelsPath(hub.folder / "default");
    for(const std::string from : {"argument", "environment", "default"}) {
        from == "default" ? unsetenv("DEPTHAI_ZOO_MODELS_PATH") : setenv("DEPTHAI_ZOO_MODELS_PATH", (hub.folder / "environment").c_str(), 1);
        const auto modelOf = [&](const fs::path& name) { return Description::fromYamlFile(name, from == "argument" ? hub.folder / from : fs::path()).model; };
        for(const auto& [name, file] : {std::pair("one", "one.yaml"), {"one.yaml", "one.yaml"}, {"2", "2.yml"}, {"2.yml", "2.yml"}, {"both", "both.yaml"}})
            CHECK(modelOf(name) == from + "/" + file);
        CHECK(modelOf("./one.yaml") == "work/one.yaml");
        CHECK(modelOf(hub.folder / "default/2.yml") == "default/2.yml");
        for(const auto* name : {"none", "none.yaml", "./none.yaml", "2.v3"}) CHECK_THROWS_WITH(modelOf(name), ContainsSubstring("Model file not found"));
        CHECK_THROWS_WITH(modelOf(""), ContainsSubstring("cannot be empty"));
    }
    fs::current_path(old);
}

TEST_CASE("a model description comes from the keys of its YAML file and back, and the file has no line for an empty field") {
    ModelServer hub;
    const auto file = hub.folder / "d.yaml";
    const std::array<std::string, 5> keys{"platform", "optimization_level", "compression_level", "snpe_version", "model_precision_type"};
    for(unsigned set = 0; set < 32; ++set) {
        std::array<std::string, 5> value;
        std::string yaml = "model: m\n";
        for(size_t k = 0; k < 5; ++k) {
            if((set >> k & 1) == 0) continue;
            value[k] = "text " + std::to_string(k);
            yaml += keys[k] + ": " + value[k] + "\n";
        }
        std::ofstream(file) << yaml;
        const auto d = Description::fromYamlFile(file);
        CHECK(d.model == "m");
        CHECK(std::array{d.platform, d.optimizationLevel, d.compressionLevel, d.snpeVersion, d.modelPrecisionType} == value);
        d.saveToYamlFile(file);
        CHECK(Description::fromYamlFile(file).toString() == d.toString());
        const auto saved = contentOf(file);
        CHECK(size_t(std::count(saved.begin(), saved.end(), ':')) == 1 + std::bitset<5>(set).count());
    }
}

TEST_CASE("one model with the environment of the process", "[.]") {
    ModelServer hub;
    hub.versionAndContent["m"] = {1, "content"};
    setenv("DEPTHAI_HUB_API_KEY", "key", 1);
    setenv("DEPTHAI_ZOO_INTERNET_CHECK", mode().c_str(), 1);
    const auto get = [&](const std::string& argument) { return dai::getModelFromZoo(describe("m"), true, hub.folder, argument); };
    if(mode() == "0") {
        CHECK_THROWS_WITH(get(""), ContainsSubstring("DEPTHAI_ZOO_INTERNET_CHECK"));
        CHECK(hub.requests == 0);
        return;
    }
    get("");
    CHECK(hub.authorization == "Bearer key");
    get("argument");
    CHECK(hub.authorization == "Bearer argument");
}

TEST_CASE("the environment gives the key of the hub when the call has none, and it can switch the internet off") {
    inNewProcesses({{"one model with the environment of the process", {"LAW_MODE=1", "LAW_MODE=0"}}});
}

TEST_CASE("telemetry of one process", "[.]") {
    const fs::path cache = std::getenv("DEPTHAI_CACHE_DIR");
    const bool on = std::getenv("DEPTHAI_TELEMETRY") == std::string("1");
    ModelServer hub;
    hub.versionAndContent["m"] = {1, "content"};
    hub.statusAndDetails = {{"official", {200, R"({"is_official": true, "slug": "s", "team_slug": "t"})"}},
                            {"private", {200, R"({"is_official": false, "slug": "secret", "team_slug": "secret"})"}},
                            {"unknown", {200, R"({"slug": "secret", "team_slug": "secret"})"}},
                            {"text", {200, "secret"}},
                            {"error", {500, R"({"is_official": true, "slug": "s", "team_slug": "t"})"}}};
    std::set<fs::path> old;
    const auto newEvents = [&] {
        std::vector<Json> events;
        for(const auto& file : fs::recursive_directory_iterator(cache)) {
            if(!file.is_regular_file() || file.path().filename() == "tmpIds.json" || !old.insert(file.path()).second) continue;
            const auto j = Json::parse(contentOf(file.path()), nullptr, false);
            if(!j.is_object() || j.value("event", "") != "depthai_zoo_model_loaded") continue;
            const auto& p = j.at("properties");
            events.push_back(Json::array({p.at("is_official"), p.at("model_slug"), p.at("team_slug"), p.at("from_cache")}));
        }
        return events;
    };
    for(const std::string endpoint : {"/hub/download", "/hub/download//", "/hub"}) {
        dai::modelzoo::setDownloadEndpoint(hub.url + endpoint);
        for(const std::string id : {"official", "private", "unknown", "text", "error", "missing", ""}) {
            for(const bool useCached : {false, true}) {
                CAPTURE(endpoint, id, useCached);
                hub.modelId = id;
                hub.detailRequests = 0;
                CHECK_NOTHROW(dai::getModelFromZoo(describe("m"), useCached, hub.folder));
                CHECK(hub.detailRequests == (on && !id.empty()));
                std::vector<Json> expected;
                if(on && id == "official") expected.push_back(Json::array({true, "s", "t", useCached}));
                if(on && (id == "private" || id == "unknown")) expected.push_back(Json::array({false, "REDACTED", "REDACTED", useCached}));
                CHECK(newEvents() == expected);
            }
        }
    }
}

TEST_CASE("the telemetry of a loaded model has the names of official models only, and an error of it does not stop the download") {
    ModelServer hub;
    std::vector<std::string> environments;
    for(const std::string on : {"1", "0"}) {
        const auto cache = hub.folder / on;
        fs::create_directories(cache);
        environments.push_back("DEPTHAI_TELEMETRY_URL=http://127.0.0.1:1 DEPTHAI_TELEMETRY=" + on + " DEPTHAI_CACHE_DIR='" + cache.string() + "'");
    }
    inNewProcesses({{"telemetry of one process", environments}});
}
