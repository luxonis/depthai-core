#include <google/protobuf/descriptor.pb.h>
#include <google/protobuf/descriptor_database.h>

#include "saved_messages.hpp"

TEST_CASE(
    "a message that is saved and loaded is the same message, except the accuracy of a rotation vector, the transformation of a point cloud and the source crop "
    "of a frame without one") {
    const auto row = seeds(10);
    Rand r(row);
    const TempFolder folder;
    forEachType(SavedMessages{}, [&](auto* type) {
        using T = std::remove_pointer_t<decltype(type)>;
        for(const bool metadataOnly : {false, true}) {
            INFO(typeid(T).name() << " metadataOnly " << metadataOnly);
            const T saved = filled<T>(r, row);
            T loaded = filled<T>(r);
            const auto before = contents(saved);
            const auto path = folder.path / (metadataOnly ? "message.pb" : "message");
            saved.save(path, metadataOnly);
            loaded.load(path);
            CHECK(Json::diff(contents(saved, !metadataOnly), contents(loaded)) == Json::array());
            CHECK(contents(saved) == before);
            if constexpr(std::is_same_v<T, dai::EncodedFrame>) {
                const auto& cam = saved.cam;
                const auto got = std::tuple(loaded.getInstanceNum(),
                                            loaded.getWidth(),
                                            loaded.getHeight(),
                                            loaded.getExposureTime(),
                                            loaded.getSensitivity(),
                                            loaded.getColorTemperature(),
                                            loaded.getLensPosition(),
                                            loaded.getLensPositionRaw(),
                                            loaded.getSensorTemperature(),
                                            loaded.getQuality(),
                                            loaded.getBitrate(),
                                            loaded.getLossless());
                CHECK((got
                       == std::tuple(saved.instanceNum,
                                     saved.width,
                                     saved.height,
                                     std::chrono::microseconds(cam.exposureTimeUs),
                                     cam.sensitivityIso,
                                     cam.wbColorTemp,
                                     cam.lensPosition,
                                     cam.lensPositionRaw,
                                     cam.sensorTemperatureC,
                                     saved.quality,
                                     saved.bitrate,
                                     saved.lossless)));
            }
        }
    });
    std::set<std::string> files;
    for(const auto& file : fs::directory_iterator(folder.path)) files.insert(file.path().filename().string());
    CHECK(files == std::set<std::string>{"message.dai", "message.pb"});
}

TEMPLATE_TEST_CASE("a detection that has only its corners is loaded with a box between these corners", "", dai::ImgDetections, dai::SpatialImgDetections) {
    TestType saved, loaded;
    auto& d = saved.detections.emplace_back();
    d.xmin = 0.125F, d.ymin = 0.25F, d.xmax = 0.5F, d.ymax = 0.75F;
    loaded.deserializeProto(saved.serializeProto());
    CHECK(loaded.detections.at(0).getBoundingBox().getOuterRect() == std::array{0.125F, 0.25F, 0.5F, 0.75F});
    CHECK(loaded.detections.at(0).boundingBox.has_value());
}

TEST_CASE("a missing file and a cut file, except one that ends behind its schema name, give an error and do not change the message") {
    Rand r(seeds(10));
    const TempFolder folder;
    const auto path = folder.path / "message.dai";
    forEachType(SavedMessages{}, [&](auto* type) {
        using T = std::remove_pointer_t<decltype(type)>;
        const T saved = filled<T>(r);
        T loaded = filled<T>(r);
        const auto before = contents(loaded);
        fs::remove(path);
        CHECK_THROWS_AS(loaded.load(path), std::runtime_error);
        saved.save(path);
        const auto size = fs::file_size(path);
        const auto endOfSchemaName = 2 + saved.serializeSchema().schemaName.size();
        auto cut = r.g() % size;
        if(cut == endOfSchemaName) ++cut;
        CAPTURE(typeid(T).name(), size, cut);
        fs::resize_file(path, cut);
        CHECK_THROWS_AS(loaded.load(path), std::runtime_error);
        CHECK(contents(loaded) == before);
    });
}

TEST_CASE("a message is saved only under a file name, and is loaded only as its own type") {
    Rand r(1);
    const TempFolder folder;
    forEachType(SavedMessages{}, [&](auto* type) {
        using T = std::remove_pointer_t<decltype(type)>;
        const T message = filled<T>(r);
        for(const auto& path : {fs::path(), folder.path / "", folder.path / ".", folder.path / ".."})
            CHECK_THROWS_AS(message.save(path), std::invalid_argument);
        CHECK(fs::is_empty(folder.path));
        message.save(folder.path / "message");
        forEachType(SavedMessages{} - Types<T>{}, [&](auto* other) {
            std::remove_pointer_t<decltype(other)> wrong{};
            CHECK_THROWS_WITH(wrong.load(folder.path / "message"), Catch::Matchers::ContainsSubstring("Schema mismatch"));
        });
        fs::remove(folder.path / "message.dai");
    });
}

#ifdef __linux__
TEST_CASE("each kind of file error of save and load has its own text, also a full disk") {
    const TempFolder folder;
    const auto path = folder.path / "new" / "message.dai";
    dai::NNData shortMessage, longMessage;
    shortMessage.setData(Bytes(10));
    longMessage.setData(Bytes(1 << 20));
    const auto errorOf = [](const auto& action) -> std::string {
        try {
            action();
        } catch(const std::runtime_error& e) {
            return e.what();
        }
        return "no error";
    };
    const auto saving = [&](const dai::NNData& message) { return errorOf([&] { message.save(path); }); };
    const auto loading = [&] { return errorOf([&] { shortMessage.load(path); }); };
    std::vector<std::string> errors{saving(shortMessage), loading()};
    fs::create_directory(path.parent_path());
    std::ofstream(path) << "no message";
    errors.push_back(loading());
    fs::remove(path);
    REQUIRE(fs::is_character_file("/dev/full"));
    fs::create_symlink("/dev/full", path);
    errors.push_back(saving(longMessage));
    errors.push_back(saving(shortMessage));
    const std::array texts{"open file for writing", "open file for reading", "parse protobuf message", "write protobuf message", "close protobuf message"};
    for(size_t i = 0; i < texts.size(); ++i) CHECK_THAT(errors[i], Catch::Matchers::StartsWith(std::string("Failed to ") + texts[i]));
}
#endif

TEST_CASE("the schema of a saved message names its type and contains each file that it needs") {
    forEachType(SavedMessages{}, [&](auto* type) {
        const auto schema = std::remove_pointer_t<decltype(type)>{}.serializeSchema();
        INFO(schema.schemaName);
        google::protobuf::FileDescriptorSet files;
        REQUIRE(files.ParseFromString(schema.schema));
        google::protobuf::SimpleDescriptorDatabase database;
        for(const auto& file : files.file()) CHECK(database.Add(file));
        google::protobuf::DescriptorPool pool(&database);
        CHECK(pool.FindMessageTypeByName(schema.schemaName) != nullptr);
    });
}
