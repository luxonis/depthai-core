#include "../../../helpers/law_test.hpp"
#include "temp_folder.hpp"
using Bytes = std::vector<uint8_t>;

static_assert(std::is_const_v<std::remove_reference_t<decltype((std::declval<const dai::Asset&>().data))>>);

namespace {
struct CurrentFolder {
    const fs::path before = fs::current_path();
    explicit CurrentFolder(const fs::path& path) {
        fs::current_path(path);
    }
    CurrentFolder(const CurrentFolder&) = delete;
    CurrentFolder& operator=(const CurrentFolder&) = delete;
    ~CurrentFolder() {
        std::error_code ignored;
        fs::current_path(before, ignored);
    }
};
void write(const fs::path& path, const Bytes& data) {
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
}
Bytes randomBytes(Rand& r, int size) {
    Bytes data(static_cast<size_t>(size));
    for(auto& byte : data) byte = static_cast<uint8_t>(r.g());
    return data;
}
uint64_t roundUp(uint64_t offset, uint64_t alignment) {
    return (offset + alignment - 1) / alignment * alignment;
}

Bytes add(dai::AssetManager& assets, const std::string& key, Bytes data, int alignment, unsigned way) {
    const auto file = key + ".bin";
    write(file, data);
    if(way == 0) assets.set(key, data, alignment);
    if(way == 1) {
        assets.set(key, Bytes(data), alignment)->data.push_back(7);
        data.push_back(7);
    }
    if(way == 2) {
        assets.set(key, fs::path(file), alignment);
        fs::remove(file);
    }
    if(way == 3) assets.setLazy(key, file, alignment);
    if(way == 4) {
        auto& loaded = assets.setLazy(key, file, alignment)->getData();
        fs::remove(file);
        if(!loaded.empty()) data[0] = ++loaded[0];
    }
    if(way == 5) {
        dai::Asset asset("old name");
        asset.setFile(fs::absolute(file), data.size());
        asset.alignment = static_cast<uint32_t>(alignment);
        assets.set(key, std::move(asset));
    }
    if(way == 6) {
        const auto asset = assets.setLazy(key, file, alignment);
        fs::remove(file);
        asset->setData(data);
    }
    return data;
}
}  // namespace

TEST_CASE("each asset is in the storage unchanged, aligned, and directly behind the asset before, also when the current folder changes") {
    const auto seed = seeds(40);
    Rand r(seed);
    const TempFolder folder;
    fs::create_directory(folder.path / "other");
    const CurrentFolder current(folder.path);
    dai::AssetManager manager(r.integer(0, 1) ? "/root/" : "");
    std::map<std::string, Bytes> expected;
    const unsigned count = seed % 8;
    for(unsigned i = 0; i < count; ++i) {
        const auto key = "asset" + std::to_string(i);
        const std::array borders{0, 1, (1 << 20) - 1, 1 << 20, (1 << 20) + 1};
        const int size = i > 0 ? r.integer(0, 3000) : borders[seed / 8 % 5];
        const int alignment = std::array{1, 2, 3, 64, 4096}[static_cast<size_t>(r.integer(0, 4))];
        expected[key] = add(manager, key, randomBytes(r, size), alignment, (seed + i) % 7);
    }
    fs::current_path(folder.path / "other");
    const auto old = randomBytes(r, r.integer(0, 100));
    const std::string prefix = r.integer(0, 1) ? "/node/1/" : "";

    auto storage = old;
    dai::AssetsMutable assets;
    assets.set("existing", 1, 2, 3);
    const auto size = manager.getSerializedSize(old.size());
    manager.serialize(assets, storage, prefix);
    REQUIRE(storage.size() == size);
    CHECK(std::equal(old.begin(), old.end(), storage.begin()));
    assets.setStorage(storage.data());
    CHECK(assets.has("existing"));
    CHECK_FALSE(assets.has("not there"));
    CHECK(assets.getAll().size() == expected.size() + 1);
    size_t end = old.size();
    for(const auto& [key, data] : expected) {
        CAPTURE(key);
        const auto view = assets.get((prefix.empty() ? manager.getRootPath() : prefix) + key);
        const auto asset = std::as_const(manager).get(key);
        const auto offset = static_cast<size_t>(view.data - storage.data());
        CHECK(offset == roundUp(end, asset->alignment));
        CHECK(view.alignment == asset->alignment);
        CHECK(asset->getSize() == data.size());
        end = offset + view.size;
        REQUIRE(end <= storage.size());
        CHECK((Bytes(view.data, view.data + view.size) == data));
        CHECK((asset->getData() == data));
    }
    CHECK(end == storage.size());
}

TEST_CASE("an asset is found by its key and by its full path") {
    dai::AssetManager manager("/root/");
    const auto asset = manager.set("a", Bytes{1});
    for(const auto* key : {"a", "/root/a"}) {
        CHECK(manager.get(key) == asset);
        CHECK(std::as_const(manager).get(key) == asset);
    }
    for(const auto* key : {"", "b", "/a", "/other/a"}) {
        CHECK(manager.get(key) == nullptr);
        CHECK(std::as_const(manager).get(key) == nullptr);
    }
    CHECK(manager.getAll() == std::vector{asset});
}

TEST_CASE("assets with one changed file are not serialized at all, and all are serialized after the repair") {
    Rand r(1);
    const TempFolder folder;
    const auto damage = GENERATE(0, 1, 2, 3);
    const auto position = GENERATE(0, 1, 2);
    CAPTURE(damage, position);
    dai::AssetManager manager;
    for(int i = 0; i < 3; ++i) {
        const auto key = std::to_string(i);
        write(folder.path / key, randomBytes(r, 100));
        manager.setLazy(key, folder.path / key, 64);
    }
    const auto key = std::to_string(position);
    if(damage == 0) fs::remove(folder.path / key);
    if(damage > 0) write(folder.path / key, randomBytes(r, std::array{0, 0, 99, 101}[static_cast<size_t>(damage)]));

    Bytes storage{42};
    dai::AssetsMutable assets;
    assets.set("2", 0, 1, 1);
    CHECK_THROWS_AS(manager.serialize(assets, storage), std::runtime_error);
    CHECK_THROWS_AS(manager.get(key)->getData(), std::runtime_error);
    CHECK(storage == Bytes{42});
    CHECK(assets.getAll().size() == 1);
    CHECK(assets.get("2").size == 1);

    const auto repaired = randomBytes(r, 100);
    write(folder.path / key, repaired);
    manager.serialize(assets, storage);
    assets.setStorage(storage.data());
    const auto view = assets.get(key);
    CHECK(Bytes(view.data, view.data + view.size) == repaired);
}

TEST_CASE("the storage of the assets has at most 4 GiB - 1 bytes, with the padding") {
    constexpr uint64_t LIMIT = 0xFFFFFFFF;
    int allowed = 0, refused = 0;
    for(const uint64_t size : {uint64_t{0}, uint64_t{1}, LIMIT - 100, LIMIT - 1, LIMIT, LIMIT + 1, uint64_t{1} << 40, ~uint64_t{0}})
        for(const uint64_t offset : {uint64_t{0}, uint64_t{1}, uint64_t{65}, uint64_t{100}, uint64_t{101}, LIMIT - 1, LIMIT, LIMIT + 1})
            for(const uint32_t alignment : {0u, 1u, 3u, 64u}) {
                CAPTURE(size, offset, alignment);
                dai::Asset asset("placeholder");
                asset.setFile("placeholder", size);
                asset.alignment = alignment;
                dai::AssetManager manager;
                manager.set(std::move(asset));
                if(alignment > 0 && offset <= LIMIT && size <= LIMIT && roundUp(offset, alignment) + size <= LIMIT) {
                    CHECK(manager.getSerializedSize(offset) == roundUp(offset, alignment) + size);
                    ++allowed;
                } else {
                    CHECK_THROWS_AS(manager.getSerializedSize(offset), std::runtime_error);
                    ++refused;
                }
            }
    CHECK(allowed > 10);
    CHECK(refused > 10);
}

TEST_CASE("a file asset is loaded one time, also by many threads") {
    Rand r(1);
    const TempFolder folder;
    const auto data = randomBytes(r, 1 << 18);
    write(folder.path / "file", data);
    for(int round = 0; round < 50; ++round) {
        dai::AssetManager manager;
        const auto asset = manager.setLazy("file", folder.path / "file");
        std::atomic<int> ready{0};
        std::array<const uint8_t*, 6> address{};
        std::vector<std::thread> threads;
        for(auto& a : address)
            threads.emplace_back([&] {
                ++ready;
                while(ready < 6) std::this_thread::yield();
                try {
                    a = asset->getData().data();
                } catch(const std::exception&) {
                    a = nullptr;
                }
            });
        for(auto& t : threads) t.join();
        REQUIRE(std::set<const uint8_t*>(address.begin(), address.end()).size() == 1);
        REQUIRE(address[0] != nullptr);
        REQUIRE((asset->getData() == data));
    }
}
