#include "depthai/common/WorldConstraints.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "depthai/common/DepthUnit.hpp"
#include "utility/WorldConstraintsUtils.hpp"

namespace dai {

namespace {

const std::vector<std::pair<ArucoDictionary, const char*>>& dictionaryNames() {
    static const std::vector<std::pair<ArucoDictionary, const char*>> names = {
        {ArucoDictionary::DICT_4X4_50, "DICT_4X4_50"},
        {ArucoDictionary::DICT_4X4_100, "DICT_4X4_100"},
        {ArucoDictionary::DICT_4X4_250, "DICT_4X4_250"},
        {ArucoDictionary::DICT_4X4_1000, "DICT_4X4_1000"},
        {ArucoDictionary::DICT_5X5_50, "DICT_5X5_50"},
        {ArucoDictionary::DICT_5X5_100, "DICT_5X5_100"},
        {ArucoDictionary::DICT_5X5_250, "DICT_5X5_250"},
        {ArucoDictionary::DICT_5X5_1000, "DICT_5X5_1000"},
        {ArucoDictionary::DICT_6X6_50, "DICT_6X6_50"},
        {ArucoDictionary::DICT_6X6_100, "DICT_6X6_100"},
        {ArucoDictionary::DICT_6X6_250, "DICT_6X6_250"},
        {ArucoDictionary::DICT_6X6_1000, "DICT_6X6_1000"},
        {ArucoDictionary::DICT_7X7_50, "DICT_7X7_50"},
        {ArucoDictionary::DICT_7X7_100, "DICT_7X7_100"},
        {ArucoDictionary::DICT_7X7_250, "DICT_7X7_250"},
        {ArucoDictionary::DICT_7X7_1000, "DICT_7X7_1000"},
        {ArucoDictionary::DICT_ARUCO_ORIGINAL, "DICT_ARUCO_ORIGINAL"},
        {ArucoDictionary::DICT_APRILTAG_16h5, "DICT_APRILTAG_16h5"},
        {ArucoDictionary::DICT_APRILTAG_25h9, "DICT_APRILTAG_25h9"},
        {ArucoDictionary::DICT_APRILTAG_36h10, "DICT_APRILTAG_36h10"},
        {ArucoDictionary::DICT_APRILTAG_36h11, "DICT_APRILTAG_36h11"},
    };
    return names;
}

const std::vector<std::pair<MarkerType, const char*>>& markerTypeNames() {
    static const std::vector<std::pair<MarkerType, const char*>> names = {
        {MarkerType::ARUCO, "ARUCO"},
        {MarkerType::LUXONIS, "LUXONIS"},
    };
    return names;
}

std::string upper(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return text;
}

bool isKnownSocket(CameraBoardSocket socket) {
    return socket >= CameraBoardSocket::CAM_A && socket <= CameraBoardSocket::CAM_J;
}

int32_t int32FromJson(const nlohmann::json& value, const std::string& what) {  // Range check: nlohmann::json get<T>() does not check the range
    if(!value.is_number_integer()) {
        throw std::invalid_argument("WorldConstraints: " + what + " must be an integer, got " + value.dump());
    }
    const auto wide = value.get<int64_t>();
    if(value.is_number_unsigned() ? value.get<uint64_t>() > static_cast<uint64_t>(std::numeric_limits<int32_t>::max())
                                  : (wide < std::numeric_limits<int32_t>::min() || wide > std::numeric_limits<int32_t>::max())) {
        throw std::invalid_argument("WorldConstraints: " + what + " is out of range: " + value.dump());
    }
    return static_cast<int32_t>(wide);
}

int32_t dictionaryMarkerCount(ArucoDictionary dictionary) {  // 0 for a value outside the enumeration
    switch(dictionary) {
        case ArucoDictionary::DICT_4X4_50:
        case ArucoDictionary::DICT_5X5_50:
        case ArucoDictionary::DICT_6X6_50:
        case ArucoDictionary::DICT_7X7_50:
            return 50;
        case ArucoDictionary::DICT_4X4_100:
        case ArucoDictionary::DICT_5X5_100:
        case ArucoDictionary::DICT_6X6_100:
        case ArucoDictionary::DICT_7X7_100:
            return 100;
        case ArucoDictionary::DICT_4X4_250:
        case ArucoDictionary::DICT_5X5_250:
        case ArucoDictionary::DICT_6X6_250:
        case ArucoDictionary::DICT_7X7_250:
            return 250;
        case ArucoDictionary::DICT_4X4_1000:
        case ArucoDictionary::DICT_5X5_1000:
        case ArucoDictionary::DICT_6X6_1000:
        case ArucoDictionary::DICT_7X7_1000:
            return 1000;
        case ArucoDictionary::DICT_ARUCO_ORIGINAL:
            return 1024;
        case ArucoDictionary::DICT_APRILTAG_16h5:
            return 30;
        case ArucoDictionary::DICT_APRILTAG_25h9:
            return 35;
        case ArucoDictionary::DICT_APRILTAG_36h10:
            return 2320;
        case ArucoDictionary::DICT_APRILTAG_36h11:
            return 587;
    }
    return 0;
}

void requireObjectWithKeys(const nlohmann::json& value, const std::string& what, const std::vector<std::string>& allowed) {
    if(!value.is_object()) {
        throw std::invalid_argument("WorldConstraints: " + what + " must be a JSON object, got " + value.dump());
    }
    for(const auto& item : value.items()) {
        if(std::find(allowed.begin(), allowed.end(), item.key()) != allowed.end()) {
            continue;
        }
        std::string accepted;
        for(const auto& key : allowed) {
            accepted += (accepted.empty() ? "\"" : ", \"") + key + "\"";
        }
        throw std::invalid_argument("WorldConstraints: unknown key \"" + item.key() + "\" in " + what + ", the accepted keys are " + accepted);
    }
}

const nlohmann::json& requiredMember(const nlohmann::json& entry, const char* key, const std::string& what) {
    const auto it = entry.find(key);
    if(it == entry.end()) {
        throw std::invalid_argument("WorldConstraints: " + what + " needs \"" + key + "\", got " + entry.dump());
    }
    return *it;
}

std::vector<nlohmann::json> listFromJson(const nlohmann::json& json, const char* key) {
    const auto it = json.find(key);
    if(it == json.end()) {
        return {};
    }
    if(!it->is_array()) {
        throw std::invalid_argument(std::string("WorldConstraints: \"") + key + "\" must be an array of entries, got " + it->dump());
    }
    return {it->begin(), it->end()};
}

CameraBoardSocket socketFromJson(const nlohmann::json& value) {
    if(value.is_number_integer()) {
        const auto socket = static_cast<CameraBoardSocket>(int32FromJson(value, "socket"));
        if(isKnownSocket(socket)) return socket;
    } else if(value.is_string()) {
        auto name = upper(value.get<std::string>());
        if(name.size() == 1) name = "CAM_" + name;
        for(int socket = static_cast<int>(CameraBoardSocket::CAM_A); socket <= static_cast<int>(CameraBoardSocket::CAM_J); ++socket) {
            if(toString(static_cast<CameraBoardSocket>(socket)) == name) return static_cast<CameraBoardSocket>(socket);
        }
    }
    throw std::invalid_argument("WorldConstraints: a socket must name a concrete socket (CAM_A..CAM_J), got " + value.dump());
}

int32_t markerIdFromJson(const nlohmann::json& value) {
    if(!value.is_number_integer() || (!value.is_number_unsigned() && value.get<int64_t>() < 0)) {
        throw std::invalid_argument("WorldConstraints: marker ids must be non-negative integers, got " + value.dump());
    }
    return int32FromJson(value, "marker id");
}

float lengthFromJson(const nlohmann::json& value, const std::string& what) {  // Meters; validate() checks the sign
    if(!value.is_number()) {
        throw std::invalid_argument("WorldConstraints: " + what + " must be a number of meters, got " + value.dump());
    }
    const auto length = value.get<double>();
    if(!std::isfinite(length) || std::abs(length) > static_cast<double>(std::numeric_limits<float>::max())) {
        throw std::invalid_argument("WorldConstraints: " + what + " is out of range: " + value.dump());
    }
    return static_cast<float>(length);
}

WorldConstraints::MarkerDistance markerDistanceFromJson(const nlohmann::json& entry) {
    const std::string what = "a \"markerDistances\" entry";
    requireObjectWithKeys(entry, what, {"markers", "markerA", "markerB", "distance"});
    WorldConstraints::MarkerDistance distance;
    if(entry.contains("markers")) {
        const auto& markers = entry.at("markers");
        if(!markers.is_array() || markers.size() != 2) {
            throw std::invalid_argument("WorldConstraints: markers must be an array of two marker ids, got " + markers.dump());
        }
        distance.markerA = markerIdFromJson(markers[0]);
        distance.markerB = markerIdFromJson(markers[1]);
        const bool hasA = entry.contains("markerA");
        const bool hasB = entry.contains("markerB");
        bool agree = true;
        if(hasA && hasB) {
            agree =
                std::minmax(markerIdFromJson(entry.at("markerA")), markerIdFromJson(entry.at("markerB"))) == std::minmax(distance.markerA, distance.markerB);
        } else if(hasA) {
            agree = markerIdFromJson(entry.at("markerA")) == distance.markerA;
        } else if(hasB) {
            agree = markerIdFromJson(entry.at("markerB")) == distance.markerB;
        }
        if(!agree) {
            throw std::invalid_argument("WorldConstraints: markers and markerA / markerB disagree");
        }
    } else {
        distance.markerA = markerIdFromJson(requiredMember(entry, "markerA", what));
        distance.markerB = markerIdFromJson(requiredMember(entry, "markerB", what));
    }
    distance.distance = lengthFromJson(requiredMember(entry, "distance", what), "distance of " + what);
    return distance;
}

WorldConstraints::MarkerSocketDistance socketDistanceFromJson(const nlohmann::json& entry) {
    const std::string what = "a \"socketDistances\" entry";
    requireObjectWithKeys(entry, what, {"marker", "socket", "distance"});
    WorldConstraints::MarkerSocketDistance distance;
    distance.marker = markerIdFromJson(requiredMember(entry, "marker", what));
    distance.socket = socketFromJson(requiredMember(entry, "socket", what));
    distance.distance = lengthFromJson(requiredMember(entry, "distance", what), "\"distance\" of " + what);
    return distance;
}

WorldConstraints::MarkerSize markerSizeFromJson(const nlohmann::json& entry) {
    const std::string what = "a \"markerSizes\" entry";
    requireObjectWithKeys(entry, what, {"marker", "size"});
    WorldConstraints::MarkerSize size;
    size.marker = markerIdFromJson(requiredMember(entry, "marker", what));
    size.size = lengthFromJson(requiredMember(entry, "size", what), "\"size\" of " + what);
    return size;
}

nlohmann::json parseDocument(const std::string& text) {  // Duplicate keys and NUL bytes are errors: nlohmann drops one value or stops at the NUL
    if(text.find('\0') != std::string::npos) {
        throw std::invalid_argument("WorldConstraints: the JSON contains a NUL byte");
    }
    std::vector<std::set<std::string>> keysOfOpenObjects;
    const nlohmann::json::parser_callback_t rejectRepeatedKeys = [&keysOfOpenObjects](int, nlohmann::json::parse_event_t event, nlohmann::json& parsed) {
        if(event == nlohmann::json::parse_event_t::object_start) {
            keysOfOpenObjects.emplace_back();
        } else if(event == nlohmann::json::parse_event_t::object_end) {
            keysOfOpenObjects.pop_back();
        } else if(event == nlohmann::json::parse_event_t::key && !keysOfOpenObjects.back().insert(parsed.get<std::string>()).second) {
            throw std::invalid_argument("WorldConstraints: the key " + parsed.dump() + " is given twice in the same object");
        }
        return true;
    };
    return nlohmann::json::parse(text, rejectRepeatedKeys);
}

}  // namespace

std::string toString(ArucoDictionary dictionary) {
    for(const auto& [value, name] : dictionaryNames()) {
        if(value == dictionary) {
            return name;
        }
    }
    return "UNKNOWN";
}

ArucoDictionary arucoDictionaryFromString(const std::string& name) {
    const auto wanted = upper(name);
    for(const auto& [value, candidate] : dictionaryNames()) {
        const auto candidateUpper = upper(candidate);  // Case-insensitive: AprilTag names keep a lowercase h (DICT_APRILTAG_36h11)
        if(wanted == candidateUpper || wanted == candidateUpper.substr(5)) {
            return value;
        }
    }
    throw std::invalid_argument("WorldConstraints: unknown dictionary \"" + name + "\"");
}

std::string toString(MarkerType type) {
    for(const auto& [value, name] : markerTypeNames()) {
        if(value == type) {
            return name;
        }
    }
    return "UNKNOWN";
}

MarkerType markerTypeFromString(const std::string& name) {
    for(const auto& [value, candidate] : markerTypeNames()) {
        if(upper(name) == upper(candidate)) {
            return value;
        }
    }
    throw std::invalid_argument("WorldConstraints: unknown markerType \"" + name + "\"");
}

WorldConstraints WorldConstraints::fromJson(const nlohmann::json& json) {
    try {
        return parseJson(json);
    } catch(const nlohmann::json::exception& ex) {
        throw std::invalid_argument(std::string("WorldConstraints: malformed JSON: ") + ex.what());
    }
}

WorldConstraints WorldConstraints::parseJson(const nlohmann::json& json) {
    if(json.is_object() && json.contains("lengthUnit")) {  // Rejects typos but keeps the input forms of earlier SDK versions
        throw std::invalid_argument("WorldConstraints: \"lengthUnit\" is not supported, every distance and size is in meters");
    }
    requireObjectWithKeys(json,
                          "the constraints",
                          {"markerType",
                           "arucoDictionary",
                           "dictionary",
                           "markerDistances",
                           "socketDistances",
                           "markerSizes",
                           "correctPrincipalPoints",
                           "markerSizeTolerance",
                           "charucoBoard"});
    WorldConstraints constraints;
    if(json.contains("markerType")) {
        const auto& type = json.at("markerType");
        constraints.markerType = type.is_string() ? markerTypeFromString(type.get<std::string>()) : static_cast<MarkerType>(int32FromJson(type, "markerType"));
    }
    std::optional<ArucoDictionary> dictionary;
    for(const char* key : {"arucoDictionary", "dictionary"}) {
        if(!json.contains(key)) continue;
        if(constraints.markerType != MarkerType::ARUCO) {
            throw std::invalid_argument("WorldConstraints: arucoDictionary applies to markerType aruco only");
        }
        const auto& value = json.at(key);
        const auto parsed = value.is_string() ? arucoDictionaryFromString(value.get<std::string>()) : static_cast<ArucoDictionary>(int32FromJson(value, key));
        if(dictionary && *dictionary != parsed) {
            throw std::invalid_argument("WorldConstraints: dictionary and arucoDictionary disagree");
        }
        dictionary = parsed;
    }
    if(dictionary) constraints.arucoDictionary = *dictionary;
    for(const auto& entry : listFromJson(json, "markerDistances")) constraints.markerDistances.push_back(markerDistanceFromJson(entry));
    for(const auto& entry : listFromJson(json, "socketDistances")) constraints.socketDistances.push_back(socketDistanceFromJson(entry));
    for(const auto& entry : listFromJson(json, "markerSizes")) constraints.markerSizes.push_back(markerSizeFromJson(entry));
    if(json.contains("correctPrincipalPoints")) {
        const auto& val = json.at("correctPrincipalPoints");
        if(!val.is_boolean()) {
            throw std::invalid_argument("WorldConstraints: \"correctPrincipalPoints\" must be a boolean, got " + val.dump());
        }
        constraints.correctPrincipalPoints = val.get<bool>();
    }
    if(json.contains("markerSizeTolerance")) {
        const auto& val = json.at("markerSizeTolerance");
        if(!val.is_number()) {
            throw std::invalid_argument("WorldConstraints: \"markerSizeTolerance\" must be a number, got " + val.dump());
        }
        constraints.markerSizeTolerance = static_cast<float>(val.get<double>());
    }
    if(json.contains("charucoBoard")) {
        const auto& board = json.at("charucoBoard");
        requireObjectWithKeys(
            board, "charucoBoard", {"squaresX", "squaresY", "squareLengthMeters", "markerLengthMeters", "arucoDictionary", "firstMarkerId", "solveBoardScale"});
        WorldConstraints::CharucoBoard config;
        config.squaresX = int32FromJson(board.at("squaresX"), "charucoBoard.squaresX");
        config.squaresY = int32FromJson(board.at("squaresY"), "charucoBoard.squaresY");
        config.squareLengthMeters = lengthFromJson(board.at("squareLengthMeters"), "charucoBoard.squareLengthMeters");
        config.markerLengthMeters = lengthFromJson(board.at("markerLengthMeters"), "charucoBoard.markerLengthMeters");
        const auto& dictionaryValue = board.at("arucoDictionary");
        config.arucoDictionary = dictionaryValue.is_string() ? arucoDictionaryFromString(dictionaryValue.get<std::string>())
                                                             : static_cast<ArucoDictionary>(int32FromJson(dictionaryValue, "charucoBoard.arucoDictionary"));
        if(board.contains("firstMarkerId")) config.firstMarkerId = markerIdFromJson(board.at("firstMarkerId"));
        if(board.contains("solveBoardScale")) {
            const auto& solveScale = board.at("solveBoardScale");
            if(!solveScale.is_boolean()) {
                throw std::invalid_argument("WorldConstraints: charucoBoard.solveBoardScale must be a boolean");
            }
            config.solveBoardScale = solveScale.get<bool>();
        }
        constraints.charucoBoard = config;
    }
    constraints.validate();
    return constraints;
}

WorldConstraints WorldConstraints::fromJsonString(const std::string& json) {
    try {
        return fromJson(parseDocument(json));
    } catch(const nlohmann::json::exception& ex) {
        throw std::invalid_argument(std::string("WorldConstraints: malformed JSON: ") + ex.what());
    }
}

WorldConstraints WorldConstraints::fromFile(const std::filesystem::path& path) {
    std::error_code error;
    if(!std::filesystem::is_regular_file(path, error)) {
        throw std::invalid_argument("WorldConstraints: " + path.string() + " is not a file");
    }
    std::ifstream stream(path, std::ios::binary);  // Binary: in text mode Windows ends the stream at a 0x1A byte
    if(!stream) {
        throw std::invalid_argument("WorldConstraints: cannot open " + path.string());
    }
    const std::string text((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    nlohmann::json json;
    try {
        json = parseDocument(text);
    } catch(const nlohmann::json::exception& ex) {
        throw std::invalid_argument("WorldConstraints: malformed JSON in " + path.string() + ": " + ex.what());
    }
    return fromJson(json);
}

nlohmann::json WorldConstraints::toJson() const {
    nlohmann::json json;
    if(charucoBoard) {
        const auto& board = *charucoBoard;
        json["charucoBoard"] = {
            {"squaresX", board.squaresX},
            {"squaresY", board.squaresY},
            {"squareLengthMeters", board.squareLengthMeters},
            {"markerLengthMeters", board.markerLengthMeters},
            {"arucoDictionary", toString(board.arucoDictionary)},
            {"firstMarkerId", board.firstMarkerId},
            {"solveBoardScale", board.solveBoardScale},
        };
        return json;
    }
    json["markerType"] = toString(markerType);
    if(markerType == MarkerType::ARUCO) {
        json["arucoDictionary"] = toString(arucoDictionary);
    }
    auto markerDistancesJson = nlohmann::json::array();
    for(const auto& distance : markerDistances) {
        markerDistancesJson.push_back({{"markers", {distance.markerA, distance.markerB}}, {"distance", distance.distance}});
    }
    json["markerDistances"] = markerDistancesJson;
    auto socketDistancesJson = nlohmann::json::array();
    for(const auto& distance : socketDistances) {
        socketDistancesJson.push_back({{"marker", distance.marker}, {"socket", toString(distance.socket)}, {"distance", distance.distance}});
    }
    json["socketDistances"] = socketDistancesJson;
    auto markerSizesJson = nlohmann::json::array();
    for(const auto& size : markerSizes) {
        markerSizesJson.push_back({{"marker", size.marker}, {"size", size.size}});
    }
    json["markerSizes"] = markerSizesJson;
    if(correctPrincipalPoints) {
        json["correctPrincipalPoints"] = true;
        json["markerSizeTolerance"] = markerSizeTolerance;
    }
    return json;
}

namespace {
float toMeters(float value, LengthUnit unit) {
    return value * getDistanceUnitScale(LengthUnit::METER, unit);
}
}  // namespace

WorldConstraints::MarkerDistance::MarkerDistance(int32_t markerA, int32_t markerB, float distance, LengthUnit unit)
    : markerA(markerA), markerB(markerB), distance(toMeters(distance, unit)) {}

WorldConstraints::MarkerSocketDistance::MarkerSocketDistance(int32_t marker, CameraBoardSocket socket, float distance, LengthUnit unit)
    : marker(marker), socket(socket), distance(toMeters(distance, unit)) {}

WorldConstraints::MarkerSize::MarkerSize(int32_t marker, float size, LengthUnit unit) : marker(marker), size(toMeters(size, unit)) {}

bool WorldConstraints::empty() const {
    return !charucoBoard && markerDistances.empty() && socketDistances.empty() && markerSizes.empty();
}

void WorldConstraints::validate() const {
    const auto checkDistance = [](float distance, const std::string& what) {
        if(!std::isfinite(distance) || distance <= 0.0f) {
            throw std::invalid_argument("WorldConstraints: " + what + " must be a positive, finite number of meters, got " + std::to_string(distance));
        }
    };
    if(charucoBoard) {
        if(!markerDistances.empty() || !socketDistances.empty() || !markerSizes.empty() || correctPrincipalPoints) {
            throw std::invalid_argument("WorldConstraints: provide charucoBoard without marker distances, sizes, or correctPrincipalPoints");
        }
        const auto& board = *charucoBoard;
        checkDistance(board.squareLengthMeters, "charucoBoard.squareLengthMeters");
        checkDistance(board.markerLengthMeters, "charucoBoard.markerLengthMeters");
        if(board.markerLengthMeters >= board.squareLengthMeters) {
            throw std::invalid_argument("WorldConstraints: charucoBoard.markerLengthMeters must be smaller than squareLengthMeters");
        }
        const auto markerCount = static_cast<int64_t>(board.squaresX) * board.squaresY / 2;
        if(board.squaresX < 3 || board.squaresY < 3 || board.firstMarkerId < 0
           || board.firstMarkerId + markerCount > dictionaryMarkerCount(board.arucoDictionary)) {
            throw std::invalid_argument("WorldConstraints: charucoBoard needs at least 3 squares per axis and marker IDs within its dictionary");
        }
    }
    std::set<std::pair<int32_t, int32_t>> measuredPairs;
    for(const auto& distance : markerDistances) {
        const std::string what = "distance between markers " + std::to_string(distance.markerA) + " and " + std::to_string(distance.markerB);
        if(!measuredPairs.insert(std::minmax(distance.markerA, distance.markerB)).second) {
            throw std::invalid_argument("WorldConstraints: " + what + " is given twice");
        }
        if(distance.markerA < 0 || distance.markerB < 0) {
            throw std::invalid_argument("WorldConstraints: " + what + " needs non-negative marker ids");
        }
        if(distance.markerA == distance.markerB) {
            throw std::invalid_argument("WorldConstraints: " + what + " refers to the same marker twice");
        }
        checkDistance(distance.distance, what);
    }
    std::set<std::pair<int32_t, CameraBoardSocket>> measuredSockets;
    for(const auto& distance : socketDistances) {
        const std::string what = "distance between marker " + std::to_string(distance.marker) + " and " + toString(distance.socket);
        if(!measuredSockets.insert({distance.marker, distance.socket}).second) {
            throw std::invalid_argument("WorldConstraints: " + what + " is given twice");
        }
        if(distance.marker < 0) {
            throw std::invalid_argument("WorldConstraints: " + what + " needs a non-negative marker id");
        }
        if(!isKnownSocket(distance.socket)) {
            throw std::invalid_argument("WorldConstraints: " + what + " needs a concrete socket (CAM_A..CAM_J)");
        }
        checkDistance(distance.distance, what);
    }
    std::set<int32_t> sizedMarkers;
    for(const auto& size : markerSizes) {
        const std::string what = "size of marker " + std::to_string(size.marker);
        if(size.marker < 0) {
            throw std::invalid_argument("WorldConstraints: " + what + " needs a non-negative marker id");
        }
        if(!sizedMarkers.insert(size.marker).second) {
            throw std::invalid_argument("WorldConstraints: " + what + " is given twice");
        }
        checkDistance(size.size, what);
    }
    if(!std::isfinite(markerSizeTolerance) || markerSizeTolerance < 0.0f) {
        throw std::invalid_argument("WorldConstraints: markerSizeTolerance must be a non-negative, finite fraction, got "
                                    + std::to_string(markerSizeTolerance));
    }
    if(toString(markerType) == "UNKNOWN") {
        throw std::invalid_argument("WorldConstraints: unknown markerType " + std::to_string(static_cast<int32_t>(markerType)));
    }
    if(toString(arucoDictionary) == "UNKNOWN") {
        throw std::invalid_argument("WorldConstraints: unknown arucoDictionary " + std::to_string(static_cast<int32_t>(arucoDictionary)));
    }
    if(markerType == MarkerType::ARUCO) {
        const auto count = dictionaryMarkerCount(arucoDictionary);
        for(const auto id : utility::referencedMarkerIds(*this)) {
            if(id >= count) {
                throw std::invalid_argument("WorldConstraints: " + toString(arucoDictionary) + " has marker ids 0.." + std::to_string(count - 1) + ", got "
                                            + std::to_string(id));
            }
        }
    }
    if(markerType == MarkerType::LUXONIS) {
        for(const auto id : utility::referencedMarkerIds(*this)) {
            if(id > kLuxonisMarkerIdMax) {
                throw std::invalid_argument("WorldConstraints: Luxonis Marker ids are 0.." + std::to_string(kLuxonisMarkerIdMax) + ", got "
                                            + std::to_string(id));
            }
        }
    }
}

namespace utility {

std::vector<int32_t> referencedMarkerIds(const WorldConstraints& constraints) {
    std::set<int32_t> ids;
    for(const auto& distance : constraints.markerDistances) {
        ids.insert(distance.markerA);
        ids.insert(distance.markerB);
    }
    for(const auto& distance : constraints.socketDistances) {
        ids.insert(distance.marker);
    }
    for(const auto& size : constraints.markerSizes) {
        ids.insert(size.marker);
    }
    return {ids.begin(), ids.end()};
}

std::vector<CameraBoardSocket> referencedSockets(const WorldConstraints& constraints) {
    std::set<CameraBoardSocket> sockets;
    for(const auto& distance : constraints.socketDistances) {
        sockets.insert(distance.socket);
    }
    return {sockets.begin(), sockets.end()};
}

}  // namespace utility
}  // namespace dai
