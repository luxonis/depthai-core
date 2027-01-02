#pragma once

#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>

#include "depthai/common/optional.hpp"

namespace dai {
namespace nn_archive {
namespace v1 {
using nlohmann::json;

#ifndef NLOHMANN_OPTIONAL_dai_nn_archive_v1_HELPER
    #define NLOHMANN_OPTIONAL_dai_nn_archive_v1_HELPER
template <typename T>
inline std::optional<T> get_stack_optional(const json& j, const char* property) {
    auto it = j.find(property);
    if(it != j.end() && !it->is_null()) {
        return j.at(property).get<std::optional<T>>();
    }
    return std::nullopt;
}

template <typename T>
inline std::optional<T> get_stack_optional(const json& j, std::string property) {
    return get_stack_optional<T>(j, property.data());
}
#endif
}  // namespace v1
}  // namespace nn_archive
}  // namespace dai

#ifndef NLOHMANN_OPT_HELPER
    #define NLOHMANN_OPT_HELPER
namespace nlohmann {
template <typename T>
struct adl_serializer<std::shared_ptr<T>> {
    static void to_json(json& j, const std::shared_ptr<T>& opt) {
        if(!opt)
            j = nullptr;
        else
            j = *opt;
    }

    static std::shared_ptr<T> from_json(const json& j) {
        if(j.is_null())
            return std::make_shared<T>();
        else
            return std::make_shared<T>(j.get<T>());
    }
};

}  // namespace nlohmann
#endif
