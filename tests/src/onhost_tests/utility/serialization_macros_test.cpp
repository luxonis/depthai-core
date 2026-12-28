#include <catch2/catch_all.hpp>
#include <cstdint>
#include <string>

#include "depthai/capabilities/CapabilityRange.hpp"
#include "depthai/common/EepromData.hpp"
#include "depthai/common/Extrinsics.hpp"
#include "depthai/pipeline/datatype/IMUData.hpp"
#include "depthai/pipeline/datatype/ImageManipConfig.hpp"
#include "depthai/pipeline/datatype/RecordControl.hpp"
#include "depthai/utility/Serialization.hpp"

static_assert((NLOHMANN_JSON_VERSION_MAJOR > 3) || ((NLOHMANN_JSON_VERSION_MAJOR == 3) && (NLOHMANN_JSON_VERSION_MINOR >= 9)),
              "DepthAI requires nlohmann/json 3.9.0 or higher");

namespace {

struct SingleFieldIntrusive {
    int a = 0;
    DEPTHAI_SERIALIZE(SingleFieldIntrusive, a);
};

struct TwoFieldsIntrusive {
    int a = 0;
    std::string b;
    DEPTHAI_SERIALIZE(TwoFieldsIntrusive, a, b);
};

struct TwelveFieldsIntrusive {
    int f1 = 0;
    int f2 = 0;
    int f3 = 0;
    int f4 = 0;
    int f5 = 0;
    int f6 = 0;
    int f7 = 0;
    int f8 = 0;
    int f9 = 0;
    int f10 = 0;
    int f11 = 0;
    std::string f12;
    DEPTHAI_SERIALIZE(TwelveFieldsIntrusive, f1, f2, f3, f4, f5, f6, f7, f8, f9, f10, f11, f12);
};

struct SingleFieldExt {
    int a = 0;
};
DEPTHAI_SERIALIZE_EXT(SingleFieldExt, a);

struct TwoFieldsExt {
    int a = 0;
    std::string b;
};
DEPTHAI_SERIALIZE_EXT(TwoFieldsExt, a, b);

struct TwelveFieldsExt {
    int f1 = 0;
    int f2 = 0;
    int f3 = 0;
    int f4 = 0;
    int f5 = 0;
    int f6 = 0;
    int f7 = 0;
    int f8 = 0;
    int f9 = 0;
    int f10 = 0;
    int f11 = 0;
    std::string f12;
};
DEPTHAI_SERIALIZE_EXT(TwelveFieldsExt, f1, f2, f3, f4, f5, f6, f7, f8, f9, f10, f11, f12);

struct OptionalIntrusive {
    int required = 11;
    std::string optionalText = "default";
    double optionalScale = 2.5;
    DEPTHAI_SERIALIZE_OPTIONAL(OptionalIntrusive, required, optionalText, optionalScale);
};

struct OptionalExt {
    int first = 7;
    std::string second = "keep";
    bool third = true;
};
DEPTHAI_SERIALIZE_OPTIONAL_EXT(OptionalExt, first, second, third);

struct EmptyStruct {
    DEPTHAI_SERIALIZE_EMPTY(EmptyStruct);
};

struct CompatIntrusive {
    int x = 0;
    std::string y;
    DEPTHAI_NLOHMANN_DEFINE_TYPE_INTRUSIVE(CompatIntrusive, x, y);
};

struct CompatNonIntrusive {
    int x = 0;
    std::string y;
};
DEPTHAI_NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CompatNonIntrusive, x, y);

struct CompatManualPaste {
    int left = 0;
    int right = 0;
    friend void to_json(nlohmann::json& nlohmann_json_j, const CompatManualPaste& nlohmann_json_t) {
        DEPTHAI_NLOHMANN_JSON_EXPAND(DEPTHAI_NLOHMANN_JSON_PASTE(DEPTHAI_NLOHMANN_JSON_TO, left, right))
    }
    friend void from_json(const nlohmann::json& nlohmann_json_j, CompatManualPaste& nlohmann_json_t) {
        DEPTHAI_NLOHMANN_JSON_EXPAND(DEPTHAI_NLOHMANN_JSON_PASTE(DEPTHAI_NLOHMANN_JSON_FROM, left, right))
    }
};

struct FieldNamesOne {
    int alpha = 0;
};
DEPTHAI_SERIALIZE_FIELD_NAMES(FieldNamesOne, alpha)

struct FieldNamesTwo {
    int alpha = 0;
    int beta = 0;
};
DEPTHAI_SERIALIZE_FIELD_NAMES(FieldNamesTwo, alpha, beta)

struct FieldNamesTwelve {
    int n1 = 0;
    int n2 = 0;
    int n3 = 0;
    int n4 = 0;
    int n5 = 0;
    int n6 = 0;
    int n7 = 0;
    int n8 = 0;
    int n9 = 0;
    int n10 = 0;
    int n11 = 0;
    int n12 = 0;
};
DEPTHAI_SERIALIZE_FIELD_NAMES(FieldNamesTwelve, n1, n2, n3, n4, n5, n6, n7, n8, n9, n10, n11, n12)

}  // namespace

TEST_CASE("DEPTHAI_SERIALIZE roundtrips 1, 2, and 12 fields across JSON, MsgPack, and LibNOP", "[Serialization]") {
    SingleFieldIntrusive one{42};
    for(const auto mode : {dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK, dai::SerializationType::LIBNOP}) {
        SingleFieldIntrusive out;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(one, mode), out, mode));
        REQUIRE(out.a == 42);
    }
    REQUIRE(one.str().find("42") != std::string::npos);

    TwoFieldsIntrusive two{7, "hello"};
    for(const auto mode : {dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK, dai::SerializationType::LIBNOP}) {
        TwoFieldsIntrusive out;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(two, mode), out, mode));
        REQUIRE(out.a == 7);
        REQUIRE(out.b == "hello");
    }

    TwelveFieldsIntrusive twelve{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, "twelve"};
    for(const auto mode : {dai::SerializationType::JSON, dai::SerializationType::JSON_MSGPACK, dai::SerializationType::LIBNOP}) {
        TwelveFieldsIntrusive out;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(twelve, mode), out, mode));
        REQUIRE(out.f1 == 1);
        REQUIRE(out.f6 == 6);
        REQUIRE(out.f11 == 11);
        REQUIRE(out.f12 == "twelve");
    }
}

TEST_CASE("DEPTHAI_SERIALIZE_EXT roundtrips 1, 2, and 12 fields", "[Serialization]") {
    SingleFieldExt one{99};
    SingleFieldExt oneOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(one, dai::SerializationType::JSON), oneOut, dai::SerializationType::JSON));
    REQUIRE(oneOut.a == 99);

    TwoFieldsExt two{3, "ext"};
    TwoFieldsExt twoOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(two, dai::SerializationType::JSON), twoOut, dai::SerializationType::JSON));
    REQUIRE(twoOut.a == 3);
    REQUIRE(twoOut.b == "ext");

    TwelveFieldsExt twelve{10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, "ext12"};
    TwelveFieldsExt twelveOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(twelve, dai::SerializationType::JSON_MSGPACK), twelveOut, dai::SerializationType::JSON_MSGPACK));
    REQUIRE(twelveOut.f1 == 10);
    REQUIRE(twelveOut.f7 == 70);
    REQUIRE(twelveOut.f11 == 110);
    REQUIRE(twelveOut.f12 == "ext12");
}

TEST_CASE("DEPTHAI_SERIALIZE_OPTIONAL and DEPTHAI_SERIALIZE_OPTIONAL_EXT preserve defaults for missing keys", "[Serialization]") {
    OptionalIntrusive intrusiveOut;
    nlohmann::json partialIntrusive = {{"required", 123}};
    partialIntrusive.get_to(intrusiveOut);
    REQUIRE(intrusiveOut.required == 123);
    REQUIRE(intrusiveOut.optionalText == "default");
    REQUIRE(intrusiveOut.optionalScale == Catch::Approx(2.5));

    OptionalIntrusive intrusiveFull{5, "updated", 9.25};
    OptionalIntrusive intrusiveRoundtrip;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(intrusiveFull, dai::SerializationType::JSON), intrusiveRoundtrip, dai::SerializationType::JSON));
    REQUIRE(intrusiveRoundtrip.required == 5);
    REQUIRE(intrusiveRoundtrip.optionalText == "updated");
    REQUIRE(intrusiveRoundtrip.optionalScale == Catch::Approx(9.25));

    OptionalExt extOut;
    nlohmann::json partialExt = {{"second", "changed"}};
    partialExt.get_to(extOut);
    REQUIRE(extOut.first == 7);
    REQUIRE(extOut.second == "changed");
    REQUIRE(extOut.third);

    OptionalExt extFull{9, "updated", false};
    OptionalExt extRoundtrip;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(extFull, dai::SerializationType::JSON), extRoundtrip, dai::SerializationType::JSON));
    REQUIRE(extRoundtrip.first == 9);
    REQUIRE(extRoundtrip.second == "updated");
    REQUIRE_FALSE(extRoundtrip.third);
}

TEST_CASE("DEPTHAI_SERIALIZE_EMPTY and DEPTHAI_SERIALIZE_FIELD_NAMES expand cleanly", "[Serialization]") {
    EmptyStruct empty;
    const nlohmann::json j = empty;
    REQUIRE(j.is_object());
    REQUIRE(j.empty());
    EmptyStruct decoded;
    j.get_to(decoded);

    const FieldNamesOne* onePtr = nullptr;
    const char* const* oneNames = depthaiSerializeFieldNames(onePtr);
    REQUIRE(std::string(oneNames[0]) == "alpha");

    const FieldNamesTwo* twoPtr = nullptr;
    const char* const* twoNames = depthaiSerializeFieldNames(twoPtr);
    REQUIRE(std::string(twoNames[0]) == "alpha");
    REQUIRE(std::string(twoNames[1]) == "beta");

    const FieldNamesTwelve* twelvePtr = nullptr;
    const char* const* twelveNames = depthaiSerializeFieldNames(twelvePtr);
    REQUIRE(std::string(twelveNames[0]) == "n1");
    REQUIRE(std::string(twelveNames[5]) == "n6");
    REQUIRE(std::string(twelveNames[11]) == "n12");
}

TEST_CASE("NlohmannJsonCompat compatibility aliases work directly", "[Serialization]") {
    CompatIntrusive intrusive{12, "compat"};
    const nlohmann::json jIntrusive = intrusive;
    const auto intrusiveOut = jIntrusive.get<CompatIntrusive>();
    REQUIRE(intrusiveOut.x == 12);
    REQUIRE(intrusiveOut.y == "compat");

    CompatNonIntrusive nonIntrusive{34, "non-intrusive"};
    const nlohmann::json jNonIntrusive = nonIntrusive;
    const auto nonIntrusiveOut = jNonIntrusive.get<CompatNonIntrusive>();
    REQUIRE(nonIntrusiveOut.x == 34);
    REQUIRE(nonIntrusiveOut.y == "non-intrusive");

    CompatManualPaste manual{56, 78};
    const nlohmann::json jManual = manual;
    const auto manualOut = jManual.get<CompatManualPaste>();
    REQUIRE(manualOut.left == 56);
    REQUIRE(manualOut.right == 78);
}

TEST_CASE("SDK template and concrete types serialize cleanly through nlohmann compat macros", "[Serialization]") {
    dai::CapabilityRange<int> range;
    range.minMax(10, 20);
    dai::CapabilityRange<int> rangeOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(range, dai::SerializationType::JSON), rangeOut, dai::SerializationType::JSON));
    REQUIRE(rangeOut.value.has_value());
    REQUIRE(std::get<std::pair<int, int>>(*rangeOut.value) == std::make_pair(10, 20));

    dai::RecordControl control;
    control.sequenceNum = 9;
    control.command = dai::RecordControl::Command::START;
    control.maxFrames = 100;
    control.maxDurationMs = 5000;
    control.maxSizeKb = 2048;
    dai::RecordControl controlOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(control, dai::SerializationType::JSON), controlOut, dai::SerializationType::JSON));
    REQUIRE(controlOut.sequenceNum == 9);
    REQUIRE(controlOut.command == dai::RecordControl::Command::START);
    REQUIRE(controlOut.maxFrames == 100);
    REQUIRE(controlOut.maxDurationMs == 5000);
    REQUIRE(controlOut.maxSizeKb == 2048);

    dai::IMUReportRotationVectorWAcc rv;
    rv.i = 0.1f;
    rv.j = 0.2f;
    rv.k = 0.3f;
    rv.real = 0.9f;
    rv.rotationVectorAccuracy = 0.05f;
    rv.sequence = 5;
    dai::IMUReportRotationVectorWAcc rvOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(rv, dai::SerializationType::JSON), rvOut, dai::SerializationType::JSON));
    REQUIRE(rvOut.i == Catch::Approx(0.1f));
    REQUIRE(rvOut.real == Catch::Approx(0.9f));
    REQUIRE(rvOut.rotationVectorAccuracy == Catch::Approx(0.05f));
    REQUIRE(rvOut.sequence == 5);

    dai::Extrinsics extrinsics;
    extrinsics.toCameraSocket = dai::CameraBoardSocket::CAM_B;
    extrinsics.toDeviceId = "dev-1";
    dai::Extrinsics extrinsicsOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(extrinsics, dai::SerializationType::JSON), extrinsicsOut, dai::SerializationType::JSON));
    REQUIRE(extrinsicsOut.toCameraSocket == dai::CameraBoardSocket::CAM_B);
    REQUIRE(extrinsicsOut.toDeviceId == "dev-1");

    dai::EepromData eeprom;
    eeprom.boardName = "OAK-D";
    dai::EepromData eepromOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(eeprom, dai::SerializationType::JSON), eepromOut, dai::SerializationType::JSON));
    REQUIRE(eepromOut.boardName == "OAK-D");

    dai::ImageManipConfig manipConfig;
    manipConfig.setOutputSize(640, 480);
    dai::ImageManipConfig manipOut;
    REQUIRE(dai::utility::deserialize(dai::utility::serialize(manipConfig, dai::SerializationType::JSON), manipOut, dai::SerializationType::JSON));
    REQUIRE(manipOut.base.outputWidth == 640);
    REQUIRE(manipOut.base.outputHeight == 480);
}
