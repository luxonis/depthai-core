#include <catch2/catch_all.hpp>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>

#include "depthai/common/optional.hpp"
#include "depthai/utility/Serialization.hpp"

namespace {

struct NonDefaultValue {
    int value;
    explicit NonDefaultValue(int v) : value(v) {}
    bool operator==(const NonDefaultValue& other) const {
        return value == other.value;
    }
};

}  // namespace

namespace nlohmann {
template <>
struct adl_serializer<NonDefaultValue> {
    static void to_json(json& j, const NonDefaultValue& v) {
        j = json{{"value", v.value}};
    }
    static NonDefaultValue from_json(const json& j) {
        return NonDefaultValue(j.at("value").get<int>());
    }
};
}  // namespace nlohmann

TEST_CASE("std::optional JSON serialization bijection preserves std::nullopt across both from_json overloads") {
    SECTION("Scalar int optional") {
        const std::optional<int> empty = std::nullopt;
        const nlohmann::json nullJson = empty;
        REQUIRE(nullJson.is_null());

        std::optional<int> viaTwoArg = 42;
        nlohmann::adl_serializer<std::optional<int>>::from_json(nullJson, viaTwoArg);
        CHECK_FALSE(viaTwoArg.has_value());

        const auto viaOneArg = nlohmann::adl_serializer<std::optional<int>>::from_json(nullJson);
        CHECK_FALSE(viaOneArg.has_value());

        const auto viaGet = nullJson.get<std::optional<int>>();
        CHECK_FALSE(viaGet.has_value());

        const std::optional<int> engaged = 137;
        const nlohmann::json valueJson = engaged;
        CHECK(nlohmann::adl_serializer<std::optional<int>>::from_json(valueJson) == engaged);
        CHECK(valueJson.get<std::optional<int>>() == engaged);
    }

    SECTION("String optional") {
        const std::optional<std::string> empty = std::nullopt;
        const nlohmann::json nullJson = empty;
        CHECK_FALSE(nlohmann::adl_serializer<std::optional<std::string>>::from_json(nullJson).has_value());
        CHECK_FALSE(nullJson.get<std::optional<std::string>>().has_value());

        const std::optional<std::string> engaged = std::string("depthai");
        const nlohmann::json valueJson = engaged;
        CHECK(nlohmann::adl_serializer<std::optional<std::string>>::from_json(valueJson) == engaged);
        CHECK(valueJson.get<std::optional<std::string>>() == engaged);
    }

    SECTION("Non-default-constructible T optional uses single-arg from_json") {
        const nlohmann::json nullJson = nullptr;
        const auto empty = nullJson.get<std::optional<NonDefaultValue>>();
        CHECK_FALSE(empty.has_value());

        const nlohmann::json valueJson = NonDefaultValue(99);
        const auto engaged = valueJson.get<std::optional<NonDefaultValue>>();
        REQUIRE(engaged.has_value());
        CHECK(*engaged == NonDefaultValue(99));
    }
}

TEST_CASE("std::optional libnop and JSON serialization roundtrip preserves engaged and empty states") {
    for(const auto& original : {std::optional<int>{std::nullopt}, std::optional<int>{0}, std::optional<int>{-12345}}) {
        const auto bytes = dai::utility::serialize(original);
        std::optional<int> decoded = 999;
        dai::utility::deserialize(bytes, decoded);
        CHECK(decoded == original);
    }
}
