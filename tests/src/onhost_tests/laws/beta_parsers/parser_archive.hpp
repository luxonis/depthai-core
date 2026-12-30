#pragma once
#include <filesystem>
#include <fstream>
#include <random>

#include "parser_law.hpp"

inline std::string tarEntry(const std::string& name, const std::string& data) {
    std::string h(512, '\0');
    const auto put = [&h](size_t at, const std::string& s) { h.replace(at, s.size(), s); };
    char number[12];
    std::snprintf(number, sizeof number, "%011o", static_cast<unsigned>(data.size()));
    put(0, name), put(100, "0000644"), put(124, number), put(148, "        "), put(156, "0"), put(257, "ustar"), put(263, "00");
    std::snprintf(number, sizeof number, "%06o", std::accumulate(h.begin(), h.end(), 0u, [](unsigned sum, char c) { return sum + static_cast<uint8_t>(c); }));
    put(148, std::string(number) + '\0');
    return h + data + std::string((512 - data.size() % 512) % 512, '\0');
}
using Shapes = std::vector<std::pair<std::string, std::vector<int64_t>>>;
inline void writeArchive(const std::filesystem::path& path, const Json& heads, const Shapes& shapes) {
    Json inputs = Json::array();
    for(const auto& [layout, shape] : shapes) {
        inputs.push_back({{"name", "image" + std::to_string(inputs.size())},
                          {"dtype", "uint8"},
                          {"input_type", inputs.empty() ? "image" : "raw"},
                          {"shape", shape},
                          {"preprocessing", {{"resize_mode", "CROP"}}}});
        if(!layout.empty()) inputs.back()["layout"] = layout;
    }
    const Json model{{"metadata", {{"name", "law"}, {"path", "model.dlc"}}}, {"inputs", inputs}, {"outputs", Json::array()}, {"heads", heads}};
    std::ofstream(path, std::ios::binary) << tarEntry("config.json", Json{{"config_version", "1.0"}, {"model", model}}.dump()) << tarEntry("model.dlc", "x")
                                          << std::string(1024, '\0');
}
inline dai::NNArchive archiveOf(const Json& heads, const Shapes& shapes) {
    const auto path = std::filesystem::temp_directory_path() / ("beta_archive_law_test" + std::to_string(std::random_device{}()) + ".tar");
    writeArchive(path, heads, shapes);
    dai::NNArchive archive(path);
    std::filesystem::remove(path);
    return archive;
}
inline dai::NNArchive archiveOf(const Json& heads, bool nhwc) {
    return archiveOf(heads, nhwc ? Shapes{{"NHWC", {1, 96, 160, 3}}} : Shapes{{"NCHW", {1, 3, 96, 160}}});
}
