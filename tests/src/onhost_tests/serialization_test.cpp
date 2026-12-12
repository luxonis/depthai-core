#include <catch2/catch_all.hpp>
#include <filesystem>
#include <fstream>
#include <future>
#include <limits>
#include <type_traits>
#include <utility>

// Include depthai library
#include <depthai/depthai.hpp>

static_assert(std::is_const_v<std::remove_reference_t<decltype((std::declval<const dai::Asset&>().data))>>);

TEST_CASE("JSON optional decoding preserves null and present values") {
    const nlohmann::json absent = nullptr;
    REQUIRE_FALSE(absent.get<std::optional<int>>().has_value());
    REQUIRE_FALSE(absent.get<std::optional<dai::EepromData>>().has_value());

    std::optional<int> restored = 7;
    absent.get_to(restored);
    REQUIRE_FALSE(restored.has_value());

    const nlohmann::json present = 42;
    REQUIRE(present.get<std::optional<int>>() == std::optional<int>{42});
    present.get_to(restored);
    REQUIRE(restored == std::optional<int>{42});
}

TEST_CASE("Camera pool serialization keeps disconnected RAW defaults") {
    auto camera = dai::node::Camera::create();
    REQUIRE(camera->getRawNumFramesPool() == 3);
    REQUIRE(camera->getMaxSizePoolRaw() == 10 * 1024 * 1024);
    camera->properties.numFramesPoolRaw = 2;
    camera->properties.maxSizePoolRaw = 4096;
    REQUIRE(camera->getRawNumFramesPool() == 2);
    REQUIRE(camera->getMaxSizePoolRaw() == 4096);
    camera->setNumFramesPools(5, 6, 7)->setMaxSizePools(100, 200, 300);
    REQUIRE(camera->getRawNumFramesPool() == 5);
    REQUIRE(camera->getMaxSizePoolRaw() == 100);
    REQUIRE(camera->properties.numFramesPoolRaw == 5);
    REQUIRE(camera->properties.maxSizePoolRaw == 100);
}

TEST_CASE("Camera pool serialization preserves automatic and explicit byte limits") {
    const auto encoding = GENERATE(dai::SerializationType::LIBNOP, dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK);
    const auto limit = GENERATE(-1, 10 * 1024 * 1024, 64 * 1024 * 1024);
    const auto count = GENERATE(-1, 3, 4);
    dai::CameraProperties properties;
    REQUIRE(properties.numFramesPoolIsp == -1);
    REQUIRE(properties.maxSizePoolIsp == -1);
    REQUIRE(properties.numFramesPoolRaw == 3);
    REQUIRE(properties.maxSizePoolRaw == 10 * 1024 * 1024);
    properties.numFramesPoolRaw = count;
    properties.maxSizePoolRaw = limit;
    properties.maxSizePoolIsp = limit;
    properties.numFramesPoolIsp = count;
    properties.maxSizePoolOutputs = 32 * 1024 * 1024;
    const auto serialized = dai::utility::serialize(properties, encoding);
    dai::CameraProperties restored;
    REQUIRE(dai::utility::deserialize(serialized, restored, encoding));
    REQUIRE(restored.maxSizePoolIsp == limit);
    REQUIRE(restored.numFramesPoolRaw == count);
    REQUIRE(restored.maxSizePoolRaw == limit);
    REQUIRE(restored.numFramesPoolIsp == count);
    REQUIRE(restored.maxSizePoolOutputs == 32 * 1024 * 1024);
}

TEST_CASE("Roundtrip") {
    dai::Pipeline p;
    auto stereo = p.create<dai::node::StereoDepth>();

    // Create ground truth properties
    stereo->setInputResolution(0xa0a0a0a0, 0xa0a0a0a0);
    stereo->setOutputSize(0x55555555, 0x55555555);
    stereo->setExtendedDisparity(true);
    stereo->properties.numFramesPool = 42;

    // Round trip
    {
        auto ser = dai::utility::serialize(stereo->properties);
        dai::node::StereoDepth::Properties des;
        dai::utility::deserialize(ser, des);
        for(uint8_t b : ser) {
            printf("%02X ", b);
        }
        printf("\n");

        REQUIRE(des.width.value() == (int)0xa0a0a0a0);
        REQUIRE(des.height.value() == (int)0xa0a0a0a0);
        REQUIRE(des.outWidth.value() == (int)0x55555555);
        REQUIRE(des.outHeight.value() == (int)0x55555555);
        REQUIRE(des.numFramesPool == 42);
    }

    // Round trip through pipeline
    {
        auto ser = p.getPipelineSchema().nodes[0].properties;
        dai::node::StereoDepth::Properties des;
        dai::utility::deserialize(ser, des);
        for(uint8_t b : ser) {
            printf("%02X ", b);
        }
        printf("\n");

        REQUIRE(des.width.value() == (int)0xa0a0a0a0);
        REQUIRE(des.height.value() == (int)0xa0a0a0a0);
        REQUIRE(des.outWidth.value() == (int)0x55555555);
        REQUIRE(des.outHeight.value() == (int)0x55555555);
        REQUIRE(des.numFramesPool == 42);
    }
}

TEST_CASE("AssetManager uses the current size of memory-backed assets") {
    dai::AssetManager assetManager;
    auto asset = assetManager.set("asset", std::vector<std::uint8_t>{1, 2});
    asset->data.push_back(3);

    REQUIRE(asset->getSize() == 3);
    REQUIRE(assetManager.getSerializedSize() == 3);
}

TEST_CASE("AssetManager snapshots eagerly loaded path assets") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_eager_path_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    auto asset = assetManager.set("asset", path);
    REQUIRE(asset->data == std::vector<std::uint8_t>{'a', 'b'});
    std::filesystem::remove(path);

    dai::AssetsMutable assets;
    std::vector<std::uint8_t> storage;
    assetManager.serialize(assets, storage);
    REQUIRE(storage == std::vector<std::uint8_t>{'a', 'b'});
}

TEST_CASE("AssetManager rejects storage beyond 4 GiB") {
    dai::Asset asset("oversized");
    asset.setFile("placeholder", static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) + 1);

    dai::AssetManager assetManager;
    assetManager.set(std::move(asset));

    REQUIRE_THROWS_WITH(assetManager.getSerializedSize(), "Asset storage cannot exceed 4 GiB");
}

TEST_CASE("AssetManager preserves the size of path-backed assets when renaming them") {
    dai::Asset asset("source");
    asset.setFile("placeholder", 42);

    dai::AssetManager assetManager;
    auto renamedAsset = assetManager.set("renamed", std::move(asset));

    REQUIRE(renamedAsset->getSize() == 42);
}

TEST_CASE("AssetManager materializes path-backed assets through const access") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_const_access_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    assetManager.setLazy("asset", path);

    const auto& constAssetManager = assetManager;
    const auto asset = constAssetManager.get("asset");
    REQUIRE(asset != nullptr);
    REQUIRE(asset->getData() == std::vector<std::uint8_t>{'a', 'b'});

    std::filesystem::remove(path);
}

TEST_CASE("Const Asset materializes private path-backed data") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_const_asset_access_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    const dai::Asset asset = [&] {
        dai::Asset value("asset");
        value.setFile(path, 2);
        return value;
    }();

    REQUIRE(asset.getData() == std::vector<std::uint8_t>{'a', 'b'});
    std::filesystem::remove(path);
}

TEST_CASE("AssetManager materializes path-backed assets once under concurrent access") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_concurrent_access_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    auto asset = assetManager.setLazy("asset", path);
    const auto readData = [asset]() { return asset->getData(); };

    auto first = std::async(std::launch::async, readData);
    auto second = std::async(std::launch::async, readData);
    REQUIRE(first.get() == std::vector<std::uint8_t>{'a', 'b'});
    REQUIRE(second.get() == std::vector<std::uint8_t>{'a', 'b'});

    std::filesystem::remove(path);
}

TEST_CASE("AssetManager serializes materialized path-backed asset data") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_materialized_data_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    auto asset = assetManager.setLazy("asset", path);
    asset->getData()[1] = 'c';
    std::filesystem::remove(path);

    dai::AssetsMutable assets;
    std::vector<std::uint8_t> storage;
    assetManager.serialize(assets, storage);
    REQUIRE(storage == std::vector<std::uint8_t>{'a', 'c'});
}

TEST_CASE("AssetManager resolves path-backed assets when they are registered") {
    const auto root = std::filesystem::temp_directory_path() / "depthai_asset_manager_relative_path_test";
    const auto sourceDirectory = root / "source";
    const auto otherDirectory = root / "other";
    std::filesystem::create_directories(sourceDirectory);
    std::filesystem::create_directories(otherDirectory);
    {
        std::ofstream stream(sourceDirectory / "asset.bin", std::ios::binary);
        stream.write("ab", 2);
    }
    {
        std::ofstream stream(otherDirectory / "asset.bin", std::ios::binary);
        stream.write("cd", 2);
    }

    const auto originalDirectory = std::filesystem::current_path();
    std::filesystem::current_path(sourceDirectory);
    dai::AssetManager assetManager;
    assetManager.setLazy("asset", "asset.bin");
    std::filesystem::current_path(otherDirectory);

    dai::AssetsMutable assets;
    std::vector<std::uint8_t> storage;
    assetManager.serialize(assets, storage);
    std::filesystem::current_path(originalDirectory);

    REQUIRE(storage == std::vector<std::uint8_t>{'a', 'b'});
    std::filesystem::remove_all(root);
}

TEST_CASE("AssetManager restores storage when a path-backed asset changes") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_serialization_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    assetManager.setLazy("asset", path);
    {
        std::ofstream stream(path, std::ios::binary | std::ios::app);
        stream.write("c", 1);
    }

    dai::AssetsMutable assets;
    std::vector<std::uint8_t> storage{42};
    REQUIRE_THROWS(assetManager.serialize(assets, storage));
    REQUIRE(storage == std::vector<std::uint8_t>{42});

    std::filesystem::remove(path);
}

TEST_CASE("AssetManager rolls back all assets when a later path-backed asset changes") {
    const auto path = std::filesystem::temp_directory_path() / "depthai_asset_manager_transaction_test.bin";
    {
        std::ofstream stream(path, std::ios::binary);
        stream.write("ab", 2);
    }

    dai::AssetManager assetManager;
    assetManager.set("first", std::vector<std::uint8_t>{1, 2});
    assetManager.setLazy("second", path);
    {
        std::ofstream stream(path, std::ios::binary | std::ios::app);
        stream.write("c", 1);
    }

    dai::AssetsMutable assets;
    assets.set("existing", 0, 1, 1);
    std::vector<std::uint8_t> storage{42};
    REQUIRE_THROWS(assetManager.serialize(assets, storage));
    REQUIRE(storage == std::vector<std::uint8_t>{42});
    REQUIRE(assets.has("existing"));
    REQUIRE_FALSE(assets.has("first"));
    REQUIRE_FALSE(assets.has("second"));

    std::filesystem::remove(path);
}
