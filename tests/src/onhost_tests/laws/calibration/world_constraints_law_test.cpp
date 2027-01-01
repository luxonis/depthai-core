#include <filesystem>
#include <fstream>

#include "../../../helpers/law_test.hpp"
#include "dictionaries.hpp"
using Catch::Matchers::ContainsSubstring;
using dai::WorldConstraints;
using J = nlohmann::json;
using S = dai::CameraBoardSocket;

namespace {
J anyForm(const std::string& name, int number, Rand& r) {
    if(r.integer(0, 1)) return number;
    auto text = name;
    for(auto& c : text) c = static_cast<char>(r.integer(0, 1) ? std::toupper(c) : std::tolower(c));
    return text;
}
const J VALID = {{"markerDistances", {{{"markers", {1, 2}}, {"distance", 0.5}}}},
                 {"socketDistances", {{{"marker", 1}, {"socket", "CAM_A"}, {"distance", 1}}}},
                 {"markerSizes", {{{"marker", 1}, {"size", 0.1}}}}};
}  // namespace

TEST_CASE("world constraints survive JSON, the other names and numbers of the documentation, and the wire") {
    Rand r(seeds(60));
    WorldConstraints c;
    const bool luxonis = r.integer(0, 3) == 0;
    const auto& dictionary = DICTIONARIES[static_cast<size_t>(r.integer(0, 20))];
    if(luxonis)
        c.markerType = dai::MarkerType::LUXONIS;
    else
        c.arucoDictionary = dictionary.value;
    const auto length = [&] { return static_cast<float>(std::pow(10, r.real(-3, 2))); };
    const std::array<int, 4> ids = {0, luxonis ? dai::kLuxonisMarkerIdMax : dictionary.markers - 1, r.integer(1, 2), r.integer(3, 4)};
    for(size_t i = 0; i < 3; ++i) {
        const int a = ids[i], b = ids[i + 1];
        const bool swapped = r.integer(0, 1) == 1;
        if(r.integer(0, 1)) c.markerDistances.emplace_back(swapped ? b : a, swapped ? a : b, length());
        if(r.integer(0, 1)) c.socketDistances.emplace_back(a, static_cast<S>(r.integer(0, 9)), length());
        if(r.integer(0, 1)) c.markerSizes.emplace_back(a, length());
    }
    const J fields = c, json = c.toJson();
    J other = json;
    other["markerType"] = anyForm(json["markerType"], static_cast<int>(c.markerType), r);
    if(!luxonis) {
        other.erase("arucoDictionary");
        other["dictionary"] = anyForm(dai::toString(c.arucoDictionary).substr(r.integer(0, 1) ? 5 : 0), static_cast<int>(c.arucoDictionary), r);
    }
    for(auto& m : other["markerDistances"]) {
        m["markerA"] = m["markers"][0], m["markerB"] = m["markers"][1];
        m.erase("markers");
    }
    for(size_t i = 0; i < c.socketDistances.size(); ++i) {
        const int socket = static_cast<int>(c.socketDistances[i].socket);
        other["socketDistances"][i]["socket"] = anyForm(std::string(r.integer(0, 1) ? "CAM_" : "") + static_cast<char>('A' + socket), socket, r);
    }
    CAPTURE(json.dump(), other.dump());
    CHECK_NOTHROW(c.validate());
    CHECK(J(WorldConstraints::fromJson(json)) == fields);
    CHECK(J(WorldConstraints::fromJsonString(json.dump())) == fields);
    CHECK(J(WorldConstraints::fromJson(other)) == fields);
    for(const auto type : {dai::SerializationType::LIBNOP, dai::SerializationType::JSON}) {
        WorldConstraints back;
        REQUIRE(dai::utility::deserialize(dai::utility::serialize(c, type), back, type));
        CHECK(J(back) == fields);
    }
    CHECK(c.empty() == (c.markerDistances.size() + c.socketDistances.size() + c.markerSizes.size() == 0));
}

TEST_CASE("the marker ids of a dictionary are the ids that OpenCV has") {
    for(const auto& dictionary : DICTIONARIES) {
        CAPTURE(dai::toString(dictionary.value));
        WorldConstraints c;
        c.arucoDictionary = dictionary.value;
        c.markerSizes = {{dictionary.markers - 1, 0.1f}};
        CHECK(WorldConstraints::fromJson(c.toJson()).arucoDictionary == dictionary.value);
        c.markerSizes = {{dictionary.markers, 0.1f}};
        CHECK_THROWS_WITH(c.validate(), ContainsSubstring("0.." + std::to_string(dictionary.markers - 1) + ", got " + std::to_string(dictionary.markers)));
    }
}

TEST_CASE("the documented JSON example has its meaning, and lengths are stored in meters") {
    const auto c = WorldConstraints::fromJsonString(R"({"markerType": "aruco", "arucoDictionary": "DICT_4X4_50",
        "markerDistances": [{"markers": [37, 43], "distance": 0.84}], "socketDistances": [{"marker": 37, "socket": "CAM_A", "distance": 1.68}],
        "markerSizes": [{"marker": 37, "size": 0.10}]})");
    CHECK(J(c.markerDistances) == J{{{"markerA", 37}, {"markerB", 43}, {"distance", 0.84f}}});
    CHECK(J(c.socketDistances) == J{{{"marker", 37}, {"socket", S::CAM_A}, {"distance", 1.68f}}});
    CHECK(J(c.markerSizes) == J{{{"marker", 37}, {"size", 0.1f}}});
    CHECK_THAT(WorldConstraints::MarkerDistance(1, 2, 84, dai::LengthUnit::CENTIMETER).distance, WithinAbs(0.84, 2e-7));
    CHECK_THAT(WorldConstraints::MarkerSocketDistance(1, S::CAM_A, 840, dai::LengthUnit::MILLIMETER).distance, WithinAbs(0.84, 2e-7));
    CHECK_THAT(WorldConstraints::MarkerSize(1, 10, dai::LengthUnit::INCH).size, WithinAbs(0.254, 2e-7));
    for(const J& more : {J{{"markerA", 1}}, J{{"markerB", 2}}, J{{"markerA", 1}, {"markerB", 2}}, J{{"markerA", 2}, {"markerB", 1}}}) {
        J pair = {{"markers", {1, 2}}, {"distance", 1}};
        pair.update(more);
        CHECK(J(WorldConstraints::fromJson({{"markerDistances", {pair}}}).markerDistances) == J{{{"markerA", 1}, {"markerB", 2}, {"distance", 1.f}}});
    }
}

TEST_CASE("validate refuses the values of the struct that JSON cannot hold") {
    const std::vector<std::function<void(WorldConstraints&)>> changes = {[](auto& c) { c.markerDistances = {{-1, 2, 1}}; },
                                                                         [](auto& c) { c.markerDistances = {{1, -2, 1}}; },
                                                                         [](auto& c) { c.markerDistances = {{1, 2, NAN}}; },
                                                                         [](auto& c) { c.socketDistances = {{-1, S::CAM_A, 1}}; },
                                                                         [](auto& c) { c.socketDistances = {{1, S::AUTO, 1}}; },
                                                                         [](auto& c) { c.socketDistances = {{1, static_cast<S>(99), 1}}; },
                                                                         [](auto& c) { c.socketDistances = {{1, S::CAM_A, INFINITY}}; },
                                                                         [](auto& c) { c.markerSizes = {{-1, 1}}; },
                                                                         [](auto& c) { c.markerSizes = {{1, NAN}}; },
                                                                         [](auto& c) { c.markerType = static_cast<dai::MarkerType>(2); },
                                                                         [](auto& c) { c.arucoDictionary = static_cast<dai::ArucoDictionary>(21); }};
    for(const auto& change : changes) {
        auto c = WorldConstraints::fromJson(VALID);
        CHECK_NOTHROW(c.validate());
        change(c);
        CHECK_THROWS_AS(c.validate(), std::invalid_argument);
    }
}

TEST_CASE("world constraints refuse each input outside of the documented form by name") {
    struct Row {
        std::string path;
        J value;
        std::string word;
    };
    const std::string d = "/markerDistances/0", s = "/socketDistances/0", z = "/markerSizes/0";
    const std::vector<Row> rows = {{"/markerDistance", J::array(), "unknown key \"markerDistance\""},
                                   {d + "/unit", "cm", "the accepted keys are \"markers\", \"markerA\", \"markerB\", \"distance\""},
                                   {s + "/unit", "cm", "unknown key \"unit\""},
                                   {z + "/unit", "cm", "unknown key \"unit\" in a \"markerSizes\" entry, the accepted keys are \"marker\", \"size\""},
                                   {"/lengthUnit", "m", "in meters"},
                                   {"/markerDistances", J::object(), "must be an array"},
                                   {"/socketDistances", 1, "must be an array"},
                                   {"/markerSizes", "x", "must be an array"},
                                   {z, J{1, 0.1}, "must be a JSON object"},
                                   {d, J{{"distance", 1}}, "needs \"markerA\""},
                                   {d, J{{"distance", 1}, {"markerA", 1}}, "needs \"markerB\""},
                                   {d, J{{"markers", {1, 2}}}, "needs \"distance\""},
                                   {s, J{{"socket", 0}, {"distance", 1}}, "needs \"marker\""},
                                   {s, J{{"marker", 0}, {"distance", 1}}, "needs \"socket\""},
                                   {s, J{{"marker", 0}, {"socket", 0}}, "needs \"distance\""},
                                   {z, J{{"size", 1}}, "needs \"marker\""},
                                   {z, J{{"marker", 1}}, "needs \"size\""},
                                   {d + "/markers", 3, "two marker ids"},
                                   {d + "/markers", J{1, 2, 3}, "two marker ids"},
                                   {d + "/markers", J{1, 1}, "same marker twice"},
                                   {d + "/markers", J{-3, 2}, "must be non-negative integers"},
                                   {d + "/markers", J{{"a", 1}, {"b", 2}}, "two marker ids"},
                                   {d + "/markers", J{2147483647, 2}, "0..49, got 2147483647"},
                                   {d + "/markers", J{1.5, 2}, "non-negative integers"},
                                   {d + "/markers", J{4294967297, 2}, "marker id is out of range"},
                                   {d + "/markers", J{UINT64_MAX, 2}, "marker id is out of range"},
                                   {d + "/markerA", 3, "disagree"},
                                   {d + "/markerB", 3, "disagree"},
                                   {"/markerDistances/1", J{{"markers", {2, 1}}, {"distance", 1}}, "given twice"},
                                   {"/socketDistances/1", VALID["socketDistances"][0], "given twice"},
                                   {"/markerSizes/1", VALID["markerSizes"][0], "given twice"},
                                   {d + "/distance", "far", "number of meters"},
                                   {d + "/distance", 0, "positive"},
                                   {s + "/distance", -0.1, "positive"},
                                   {z + "/size", 0, "positive"},
                                   {z + "/size", 1e40, "out of range"},
                                   {z + "/size", 1e-60, "positive"},
                                   {s + "/socket", "Z", "concrete socket"},
                                   {s + "/socket", "AUTO", "concrete socket"},
                                   {s + "/socket", 99, "must name a concrete socket"},
                                   {s + "/socket", -1, "concrete socket"},
                                   {s + "/socket", 4294967296, "socket is out of range"},
                                   {"/markerType", "cctag", "unknown markerType"},
                                   {"/markerType", 7, "unknown markerType"},
                                   {"/markerType", 0.5, "markerType must be an integer"},
                                   {"/markerType", 4294967296, "markerType is out of range"},
                                   {"/arucoDictionary", "DICT_9X9", "unknown dictionary"},
                                   {"/arucoDictionary", 21, "unknown arucoDictionary"},
                                   {"/dictionary", -1, "unknown arucoDictionary"},
                                   {"/dictionary", -4294967296, "dictionary is out of range"}};
    const auto refuses = [](const std::function<void()>& read, const std::string& word) {
        CHECK_THROWS_MATCHES(read(), std::invalid_argument, Catch::Matchers::MessageMatches(ContainsSubstring(word)));
    };
    for(const auto& row : rows) {
        J json = VALID;
        json[J::json_pointer(row.path)] = row.value;
        CAPTURE(json.dump());
        refuses([&] { WorldConstraints::fromJsonString(json.dump()); }, row.word);
    }
    refuses([] { WorldConstraints::fromJson({{"markerSizes", "\xff"}}); }, "malformed JSON");
    refuses([] { WorldConstraints::fromJson({{"markerSizes", {{{"marker", 1}, {"size", NAN}}}}}); }, "out of range");

    const std::vector<std::pair<std::string, std::string>> texts = {
        {R"({"markerType": "LUXONIS", "dictionary": 0})", "aruco only"},
        {R"({"markerType": "LUXONIS", "markerSizes": [{"marker": 6, "size": 0.1}]})", "0..5, got 6"},
        {R"({"markerSizes": [{"marker": 1, "size": 1}], "markerSizes": []})", "\"markerSizes\" is given twice"},
        {R"({"dictionary": "4X4_100", "arucoDictionary": "DICT_4X4_50"})", "disagree"},
        {R"({"markerSizes": [{"marker": 1, "size": 1, "size": 0.1}]})", "\"size\" is given twice"},
        {R"([1, 2])", "must be a JSON object"},
        {"{not json", "malformed JSON"},
        {"{} {}", "malformed JSON"},
        {"{}\x1a{}", "malformed JSON"},
        {std::string("{}\0{}", 5), "NUL"}};
    const auto file = std::filesystem::temp_directory_path() / ("law" + std::to_string(std::random_device{}()) + ".json");
    for(const auto& [text, word] : texts) {
        CAPTURE(text);
        std::ofstream(file, std::ios::binary) << text;
        refuses([&, text = text] { WorldConstraints::fromJsonString(text); }, word);
        refuses([&] { WorldConstraints::fromFile(file); }, word);
    }
    std::ofstream(file, std::ios::binary) << VALID << "\n\n";
    CHECK(J(WorldConstraints::fromFile(file)) == J(WorldConstraints::fromJson(VALID)));
    std::filesystem::remove(file);
    CHECK_THROWS_AS(WorldConstraints::fromFile(file), std::invalid_argument);
    CHECK_THROWS_AS(WorldConstraints::fromFile(file.parent_path()), std::invalid_argument);
}

TEST_CASE("a pipeline and a node refuse empty constraints and keep constraints until they are cleared") {
    dai::Pipeline p(false);
    const auto node = p.create<dai::node::DynamicCalibration>();
    CHECK_THROWS_AS(p.setAutoCalibrationWorldConstraints(WorldConstraints{}), std::invalid_argument);
    CHECK_THROWS_AS(node->setWorldConstraints(WorldConstraints{}), std::invalid_argument);
    CHECK_FALSE((p.getAutoCalibrationWorldConstraints() || node->getWorldConstraints()));
    p.setAutoCalibrationWorldConstraintsFromJson(VALID.dump());
    node->setWorldConstraintsFromJson(VALID.dump());
    const J expected = WorldConstraints::fromJson(VALID);
    CHECK((J(p.getAutoCalibrationWorldConstraints().value()) == expected && J(node->getWorldConstraints().value()) == expected));
    p.clearAutoCalibrationWorldConstraints();
    node->clearWorldConstraints();
    CHECK_FALSE((p.getAutoCalibrationWorldConstraints() || node->getWorldConstraints()));
}
