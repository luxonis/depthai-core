#pragma once

#include <archive.h>
#include <archive_entry.h>

#include <catch2/catch_test_macros.hpp>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <nlohmann/json.hpp>
#include <optional>
#include <string>

#include "depthai/nn_archive/NNArchive.hpp"

namespace nn_archive_test {

constexpr uint32_t INPUT_WIDTH = 512;
constexpr uint32_t INPUT_HEIGHT = 288;

inline const std::string rvc2ngHeader = std::string("bhdr", 4) + std::string(12, '\0') + "bver" + std::string(4, '\0');

inline void addArchiveEntry(struct archive* archive, const char* name, const std::string& data) {
    std::unique_ptr<struct archive_entry, decltype(&archive_entry_free)> entry(archive_entry_new(), &archive_entry_free);
    archive_entry_set_pathname(entry.get(), name);
    archive_entry_set_size(entry.get(), static_cast<la_int64_t>(data.size()));
    archive_entry_set_filetype(entry.get(), AE_IFREG);
    archive_entry_set_perm(entry.get(), 0644);
    REQUIRE(archive_write_header(archive, entry.get()) == ARCHIVE_OK);
    if(!data.empty()) {
        REQUIRE(archive_write_data(archive, data.data(), data.size()) == static_cast<la_ssize_t>(data.size()));
    }
}

inline nlohmann::json quasiConfig(const std::string& modelFile, const std::optional<std::string>& resizeMode) {
    nlohmann::json preprocessing = {
        {"mean", {0.0, 0.0, 0.0}}, {"scale", {1.0, 1.0, 1.0}}, {"reverse_channels", false}, {"interleaved_to_planar", true}, {"dai_type", nullptr}};
    if(resizeMode.has_value()) preprocessing["resize_mode"] = *resizeMode;

    nlohmann::json input = {{"name", "images"},
                            {"dtype", "uint8"},
                            {"input_type", "image"},
                            {"shape", {1, INPUT_HEIGHT, INPUT_WIDTH, 3}},
                            {"layout", "NHWC"},
                            {"preprocessing", preprocessing}};
    nlohmann::json output = {{"name", "output"}, {"dtype", "uint8"}, {"shape", {1, 85, 3024}}};
    nlohmann::json headMetadata = {{"classes", nlohmann::json::array({"person"})},
                                   {"n_classes", 1},
                                   {"iou_threshold", 0.5},
                                   {"conf_threshold", 0.5},
                                   {"max_det", 300},
                                   {"yolo_outputs", nlohmann::json::array({"output"})},
                                   {"subtype", "yolov6r2"}};
    nlohmann::json head = {{"parser", "YOLO"}, {"metadata", headMetadata}, {"outputs", nlohmann::json::array({"output"})}};
    nlohmann::json model = {{"metadata", {{"name", "quasi"}, {"path", modelFile}, {"precision", "int8"}}},
                            {"inputs", nlohmann::json::array({input})},
                            {"outputs", nlohmann::json::array({output})},
                            {"heads", nlohmann::json::array({head})}};
    return {{"config_version", "1.0"}, {"model", model}};
}

inline void writeQuasiArchive(const std::filesystem::path& path,
                              const std::string& modelFile,
                              const std::string& modelData,
                              const std::optional<std::string>& resizeMode) {
    std::unique_ptr<struct archive, decltype(&archive_write_free)> archive(archive_write_new(), &archive_write_free);
    REQUIRE(archive_write_set_format_ustar(archive.get()) == ARCHIVE_OK);
    REQUIRE(archive_write_open_filename(archive.get(), path.string().c_str()) == ARCHIVE_OK);
    addArchiveEntry(archive.get(), "config.json", quasiConfig(modelFile, resizeMode).dump());
    addArchiveEntry(archive.get(), modelFile.c_str(), modelData);
    REQUIRE(archive_write_close(archive.get()) == ARCHIVE_OK);
}

inline dai::NNArchive loadQuasiArchive(const std::string& modelFile, const std::optional<std::string>& resizeMode, const std::string& modelData = "") {
    struct TemporaryArchive {
        std::filesystem::path path;
        ~TemporaryArchive() {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    } file{"nn_archive_test_" + modelFile + ".tar"};
    writeQuasiArchive(file.path, modelFile, modelData, resizeMode);
    return {file.path};
}

}  // namespace nn_archive_test
