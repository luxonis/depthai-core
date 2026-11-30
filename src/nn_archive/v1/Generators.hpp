//  To parse this JSON data, first install
//
//      json.hpp  https://github.com/nlohmann/json
//
//  Then include this file, and then do
//
//     Generators.hpp data = nlohmann::json::parse(jsonString);

#pragma once

#include <nlohmann/json.hpp>
#include <optional>
#include <stdexcept>

#include "depthai/nn_archive/v1/Config.hpp"
#include "depthai/nn_archive/v1/DataType.hpp"
#include "depthai/nn_archive/v1/Head.hpp"
#include "depthai/nn_archive/v1/Input.hpp"
#include "depthai/nn_archive/v1/InputType.hpp"
#include "depthai/nn_archive/v1/Metadata.hpp"
#include "depthai/nn_archive/v1/MetadataClass.hpp"
#include "depthai/nn_archive/v1/Model.hpp"
#include "depthai/nn_archive/v1/Output.hpp"
#include "depthai/nn_archive/v1/PreprocessingBlock.hpp"
#include "depthai/nn_archive/v1/RuntimeDependencies.hpp"
#include "helper.hpp"

namespace dai {
namespace nn_archive {
namespace v1 {
void from_json(const json& j, PreprocessingBlock& x);
void to_json(json& j, const PreprocessingBlock& x);

void from_json(const json& j, Input& x);
void to_json(json& j, const Input& x);

void from_json(const json& j, MetadataClass& x);
void to_json(json& j, const MetadataClass& x);

void from_json(const json& j, Output& x);
void to_json(json& j, const Output& x);

void from_json(const json& j, RuntimeImplementation& x);
void to_json(json& j, const RuntimeImplementation& x);

void from_json(const json& j, SNPEUDOPackage& x);
void to_json(json& j, const SNPEUDOPackage& x);

void from_json(const json& j, RuntimeDependencies& x);
void to_json(json& j, const RuntimeDependencies& x);

void from_json(const json& j, Model& x);
void to_json(json& j, const Model& x);

void from_json(const json& j, Config& x);
void to_json(json& j, const Config& x);

void from_json(const json& j, DataType& x);
void to_json(json& j, const DataType& x);

void from_json(const json& j, InputType& x);
void to_json(json& j, const InputType& x);

inline void from_json(const json& j, PreprocessingBlock& x) {
    x.daiType = get_stack_optional<std::string>(j, "dai_type");
    x.interleavedToPlanar = get_stack_optional<bool>(j, "interleaved_to_planar");
    x.mean = get_stack_optional<std::vector<double>>(j, "mean");
    x.reverseChannels = get_stack_optional<bool>(j, "reverse_channels");
    x.scale = get_stack_optional<std::vector<double>>(j, "scale");
    x.resizeMode = get_stack_optional<std::string>(j, "resize_mode");
    if(x.resizeMode && *x.resizeMode != "CROP" && *x.resizeMode != "STRETCH" && *x.resizeMode != "LETTERBOX") {
        throw std::runtime_error("Invalid preprocessing resize_mode: " + *x.resizeMode);
    }
}

inline void to_json(json& j, const PreprocessingBlock& x) {
    j = json::object();
    j["dai_type"] = x.daiType;
    j["interleaved_to_planar"] = x.interleavedToPlanar;
    j["mean"] = x.mean;
    j["reverse_channels"] = x.reverseChannels;
    j["scale"] = x.scale;
    j["resize_mode"] = x.resizeMode;
}

inline void from_json(const json& j, Input& x) {
    x.dtype = j.at("dtype").get<DataType>();
    x.inputType = j.at("input_type").get<InputType>();
    x.layout = get_stack_optional<std::string>(j, "layout");
    x.name = j.at("name").get<std::string>();
    x.preprocessing = j.at("preprocessing").get<PreprocessingBlock>();
    x.shape = j.at("shape").get<std::vector<int64_t>>();
}

inline void to_json(json& j, const Input& x) {
    j = json::object();
    j["dtype"] = x.dtype;
    j["input_type"] = x.inputType;
    j["layout"] = x.layout;
    j["name"] = x.name;
    j["preprocessing"] = x.preprocessing;
    j["shape"] = x.shape;
}

inline void from_json(const json& j, MetadataClass& x) {
    x.name = j.at("name").get<std::string>();
    x.path = j.at("path").get<std::string>();
    x.precision = get_stack_optional<DataType>(j, "precision");
}

inline void to_json(json& j, const MetadataClass& x) {
    j = json::object();
    j["name"] = x.name;
    j["path"] = x.path;
    j["precision"] = x.precision;
}

inline void from_json(const json& j, Output& x) {
    x.dtype = j.at("dtype").get<DataType>();
    x.layout = get_stack_optional<std::string>(j, "layout");
    x.name = j.at("name").get<std::string>();
    x.shape = get_stack_optional<std::vector<int64_t>>(j, "shape");
}

inline void to_json(json& j, const Output& x) {
    j = json::object();
    j["dtype"] = x.dtype;
    j["layout"] = x.layout;
    j["name"] = x.name;
    j["shape"] = x.shape;
}

namespace detail {
// Same rules as luxonis-ml: a normalized relative POSIX path that stays inside
// the archive, has no Windows drive and is not config.json.
inline void validateRuntimeDependencyPath(const std::string& path) {
    const auto invalid = [&path]() { return std::invalid_argument("Invalid NNArchive runtime dependency path: " + path); };
    // Python treats any first character followed by ':' as a Windows drive. The
    // path is UTF-8, so the first character can take up to four bytes.
    const auto lead = path.empty() ? 0U : static_cast<unsigned char>(path[0]);
    std::size_t firstCharSize = 1;
    if(lead >= 0xF0U) {
        firstCharSize = 4;
    } else if(lead >= 0xE0U) {
        firstCharSize = 3;
    } else if(lead >= 0xC0U) {
        firstCharSize = 2;
    }
    const bool hasDrive = path.size() > firstCharSize && path[firstCharSize] == ':';
    if(path.empty() || path == "config.json" || path.find_first_of(std::string("\\\0", 2)) != std::string::npos || hasDrive) {
        throw invalid();
    }
    for(std::size_t start = 0;;) {
        const auto end = path.find('/', start);
        const auto part = path.substr(start, end == std::string::npos ? std::string::npos : end - start);
        if(part.empty() || part == "." || part == "..") throw invalid();
        if(end == std::string::npos) break;
        start = end + 1;
    }
}
}  // namespace detail

inline void from_json(const json& j, RuntimeImplementation& x) {
    j.at("runtime").get_to(x.runtime);
    j.at("path").get_to(x.path);
    detail::validateRuntimeDependencyPath(x.path);
    if(j.size() != 2 || x.runtime.empty()) throw std::invalid_argument("Invalid NNArchive runtime implementation metadata");
}

inline void to_json(json& j, const RuntimeImplementation& x) {
    j = {{"runtime", x.runtime}, {"path", x.path}};
}

inline void from_json(const json& j, SNPEUDOPackage& x) {
    j.at("registration").get_to(x.registration);
    j.at("implementations").get_to(x.implementations);
    detail::validateRuntimeDependencyPath(x.registration);
    if(j.size() != 2 || x.implementations.empty()) throw std::invalid_argument("Invalid NNArchive SNPE UDO package metadata");
}

inline void to_json(json& j, const SNPEUDOPackage& x) {
    j = {{"registration", x.registration}, {"implementations", x.implementations}};
}

inline void from_json(const json& j, RuntimeDependencies& x) {
    j.at("snpe_udo").get_to(x.snpeUdo);
    if(j.size() != 1 || x.snpeUdo.empty()) throw std::invalid_argument("Invalid NNArchive runtime_dependencies metadata");
}

inline void to_json(json& j, const RuntimeDependencies& x) {
    j = {{"snpe_udo", x.snpeUdo}};
}

inline void from_json(const json& j, Model& x) {
    x.heads = get_stack_optional<std::vector<Head>>(j, "heads");
    x.inputs = j.at("inputs").get<std::vector<Input>>();
    x.metadata = j.at("metadata").get<MetadataClass>();
    x.outputs = j.at("outputs").get<std::vector<Output>>();
    x.runtimeDependencies = get_stack_optional<RuntimeDependencies>(j, "runtime_dependencies");
}

inline void to_json(json& j, const Model& x) {
    j = json::object();
    j["heads"] = x.heads;
    j["inputs"] = x.inputs;
    j["metadata"] = x.metadata;
    j["outputs"] = x.outputs;
    if(x.runtimeDependencies) j["runtime_dependencies"] = *x.runtimeDependencies;
}

inline void from_json(const json& j, Config& x) {
    x.configVersion = get_stack_optional<std::string>(j, "config_version");
    x.model = j.at("model").get<Model>();
}

inline void to_json(json& j, const Config& x) {
    j = json::object();
    j["config_version"] = x.configVersion;
    j["model"] = x.model;
}

inline void from_json(const json& j, DataType& x) {
    if(j == "boolean")
        x = DataType::BOOLEAN;
    else if(j == "float16")
        x = DataType::FLOAT16;
    else if(j == "float32")
        x = DataType::FLOAT32;
    else if(j == "float64")
        x = DataType::FLOAT64;
    else if(j == "int16")
        x = DataType::INT16;
    else if(j == "int32")
        x = DataType::INT32;
    else if(j == "int4")
        x = DataType::INT4;
    else if(j == "int64")
        x = DataType::INT64;
    else if(j == "int8")
        x = DataType::INT8;
    else if(j == "string")
        x = DataType::STRING;
    else if(j == "uint16")
        x = DataType::UINT16;
    else if(j == "uint32")
        x = DataType::UINT32;
    else if(j == "uint4")
        x = DataType::UINT4;
    else if(j == "uint64")
        x = DataType::UINT64;
    else if(j == "uint8")
        x = DataType::UINT8;
    else {
        throw std::runtime_error("Input JSON does not conform to schema!");
    }
}

inline void to_json(json& j, const DataType& x) {
    switch(x) {
        case DataType::BOOLEAN:
            j = "boolean";
            break;
        case DataType::FLOAT16:
            j = "float16";
            break;
        case DataType::FLOAT32:
            j = "float32";
            break;
        case DataType::FLOAT64:
            j = "float64";
            break;
        case DataType::INT16:
            j = "int16";
            break;
        case DataType::INT32:
            j = "int32";
            break;
        case DataType::INT4:
            j = "int4";
            break;
        case DataType::INT64:
            j = "int64";
            break;
        case DataType::INT8:
            j = "int8";
            break;
        case DataType::STRING:
            j = "string";
            break;
        case DataType::UINT16:
            j = "uint16";
            break;
        case DataType::UINT32:
            j = "uint32";
            break;
        case DataType::UINT4:
            j = "uint4";
            break;
        case DataType::UINT64:
            j = "uint64";
            break;
        case DataType::UINT8:
            j = "uint8";
            break;
        default:
            throw std::runtime_error("Unexpected value in enumeration \"[object Object]\": " + std::to_string(static_cast<int>(x)));
    }
}

inline void from_json(const json& j, InputType& x) {
    if(j == "image")
        x = InputType::IMAGE;
    else if(j == "raw")
        x = InputType::RAW;
    else {
        throw std::runtime_error("Input JSON does not conform to schema!");
    }
}

inline void to_json(json& j, const InputType& x) {
    switch(x) {
        case InputType::IMAGE:
            j = "image";
            break;
        case InputType::RAW:
            j = "raw";
            break;
        default:
            throw std::runtime_error("Unexpected value in enumeration \"[object Object]\": " + std::to_string(static_cast<int>(x)));
    }
}
}  // namespace v1
}  // namespace nn_archive
}  // namespace dai
