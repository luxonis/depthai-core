#include <depthai/schemas/common.pb.h>

#include "released_files.hpp"
#include "saved_messages.hpp"

TEST_CASE("a file that depthai 3.13.0 saved gives the same message, where only a new field can be more, and is saved again under the same schema name") {
    const TempFolder folder;
    size_t i = 0;
    forEachType(SavedMessages{}, [&](auto* type) {
        const auto& file = SAVED_BY_DEPTHAI_3_13_0.at(i++);
        INFO(file.type);
        std::string bytes;
        for(const char* c = file.hex; *c; c += 2) bytes += static_cast<char>(std::stoi(std::string(c, 2), nullptr, 16));
        const auto path = folder.path / (std::string(file.type) + ".dai");
        std::ofstream(path, std::ios::binary) << bytes;

        std::remove_pointer_t<decltype(type)> message{};
        message.load(path);
        for(const auto& change : Json::diff(Json::parse(file.contentsInThatRelease), contents(message))) {
            INFO(change);
            const std::string place = change["path"];
            const bool newField = change["op"] == "add" && place.back() != '-';
            CHECK(newField);
        }
        dai::proto::common::ProtoSerializableMessage released;
        REQUIRE(released.ParseFromString(bytes));
        for(const bool metadataOnly : {true, false}) {
            message.save(path, metadataOnly);
            std::ifstream stream(path, std::ios::binary);
            dai::proto::common::ProtoSerializableMessage saved;
            REQUIRE(saved.ParseFromIstream(&stream));
            CHECK(saved.metadata_only() == metadataOnly);
            CHECK(saved.schema_name() == released.schema_name());
        }
    });
    CHECK(i == SAVED_BY_DEPTHAI_3_13_0.size());
}
