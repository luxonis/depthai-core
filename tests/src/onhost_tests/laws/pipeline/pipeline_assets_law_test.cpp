#include <fstream>

#include "../../../helpers/law_test.hpp"
using Catch::Matchers::ContainsSubstring;
using Bytes = std::vector<uint8_t>;

namespace {
struct Plain : dai::node::CustomThreadedNode<Plain> {
    void run() override {}
};
struct TempFile {
    const std::filesystem::path path = std::filesystem::temp_directory_path() / ("assets-law-" + std::to_string(std::random_device{}()));
    explicit TempFile(const Bytes& data) {
        std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    }
    ~TempFile() {
        std::error_code ignored;
        std::filesystem::remove(path, ignored);
    }
};
}  // namespace

TEST_CASE("the pipeline sends each asset of itself and of its nodes at an aligned place, and loadResource finds it by its short name and its full name") {
    Rand r(seeds(20));
    dai::Pipeline p(false);
    std::vector<std::shared_ptr<dai::Node>> nodes;
    std::deque<TempFile> files;
    std::map<std::string, Bytes> expected;
    std::map<std::string, int64_t> alignments;
    for(int n = 0; n < 4; ++n) {
        if(n > 0) nodes.push_back(p.create<Plain>());
        const auto root = n > 0 ? "/node/" + std::to_string(nodes.back()->id) + "/" : "/pipeline/";
        auto& manager = n > 0 ? nodes.back()->getAssetManager() : p.getAssetManager();
        if(n > 0) manager.setRootPath(root);  // As the firmware does: it loads the assets
        for(int i = r.integer(0, 3); i > 0; --i) {
            const auto key = "asset" + std::to_string(i);
            dai::Asset asset(key);
            asset.alignment = std::array<uint32_t, 3>{1, 4, 64}[static_cast<size_t>(r.integer(0, 2))];
            asset.data.resize(static_cast<size_t>(r.integer(0, 1) ? r.integer(0, 5) : 64));
            for(auto& byte : asset.data) byte = static_cast<uint8_t>(r.g());
            auto& data = expected[root + key] = asset.data;
            alignments[root + key] = asset.alignment;
            const int form = r.integer(0, 3);
            if(form == 0) manager.set(key, data, static_cast<int>(asset.alignment));
            if(form == 1) manager.set(key, files.emplace_back(data).path, static_cast<int>(asset.alignment));
            if(form < 2) continue;
            if(form == 2) {
                manager.set(std::move(asset));
                continue;
            }
            const auto lazy = manager.setLazy(key, files.emplace_back(data).path, static_cast<int>(asset.alignment));
            if(r.integer(0, 1)) lazy->getData().push_back(7), data.push_back(7);  // The change in the memory counts, not the file
            CHECK(lazy->getSize() == data.size());
        }
    }
    dai::PipelineSchema schema;
    dai::Assets assets;
    Bytes storage;
    p.serialize(schema, assets, storage);
    std::map<std::string, Bytes> got;
    std::vector<std::array<int64_t, 3>> places;  // Start, alignment and end
    const nlohmann::json map = nlohmann::json(assets)["map"];
    for(const auto& [name, a] : map.items()) {
        const size_t offset = a["offset"], size = a["size"];
        REQUIRE(offset + size <= storage.size());
        got[name] = Bytes(storage.begin() + offset, storage.begin() + offset + size);
        places.push_back({static_cast<int64_t>(offset), alignments.at(name), static_cast<int64_t>(offset + size)});
    }
    CHECK(got == expected);
    // At the same start, the asset with the largest alignment made the gap before it
    std::sort(places.begin(), places.end(), [](const auto& a, const auto& b) { return std::pair(a[0], -a[1]) < std::pair(b[0], -b[1]); });
    int64_t last = 0;
    for(const auto& [start, alignment, end] : places) {
        CHECK((start % alignment == 0 && start - last < alignment));
        last = std::max(last, end);
    }
    CHECK(int64_t(storage.size()) == last);
    const auto json = p.serializeToJson(true);
    CHECK((json["assets"] == nlohmann::json(assets) && json["assetStorage"].get<Bytes>() == storage));
    CHECK_FALSE(p.serializeToJson(false).contains("assets"));

    for(const auto& node : nodes) {
        const auto own = "/node/" + std::to_string(node->id) + "/";
        for(const auto& [name, data] : expected) {
            CHECK(node->loadResource("asset:" + name) == data);
            if(name.rfind(own, 0) == 0) CHECK(node->loadResource("asset:" + name.substr(own.size())) == data);
        }
        if(expected.count(own + "asset1")) CHECK(node->moveResource("asset:asset1") == expected[own + "asset1"]);
        expected.erase(own + "asset1");
        for(const std::string bad : {"asset:missing", "asset:/pipeline/missing", "file:asset1", "asset1"})
            CHECK_THROWS_AS(node->loadResource(bad), std::invalid_argument);
    }
}

TEST_CASE("the error for a missing file of an asset says that the file does not exist, and two managers can have the same asset") {
    dai::AssetManager manager;
    const auto missing = ContainsSubstring("doesn't exist");
    CHECK_THROWS_WITH(manager.set("a", "/no/such/file"), missing);
    CHECK_THROWS_WITH(manager.setLazy("a", "/no/such/file"), missing);
    dai::AssetManager other;
    other.addExisting({manager.set("b", Bytes{4})});
    CHECK((other.size() == 1 && other.get("b") == manager.get("b")));
    CHECK_THROWS_AS(other.addExisting({manager.get("b")}), std::logic_error);  // The key exists
    manager.remove("b");
    const auto asset = manager.setLazy("a", TempFile({1, 2, 3}).path);  // The file is gone at once
    CHECK_THROWS_WITH(asset->getData(), missing);
    dai::AssetsMutable assets;
    Bytes storage{9};
    CHECK_THROWS_WITH(manager.serialize(assets, storage, "/x/"), missing);
    CHECK(storage == Bytes{9});
}
