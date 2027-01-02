#pragma once
#include <archive.h>
#include <archive_entry.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <map>
#include <nlohmann/json.hpp>
#include <random>

#include "../../../helpers/law_test.hpp"
using nlohmann::json;
using Bytes = std::vector<uint8_t>;
using Files = std::vector<std::pair<std::string, Bytes>>;
using Setup = std::function<void(struct archive*)>;

struct TempFolder {
    std::filesystem::path path = std::filesystem::temp_directory_path() / ("dai-law-archive-" + std::to_string(std::random_device{}()));
    TempFolder() {
        std::filesystem::create_directories(path);
    }
    ~TempFolder() {
        std::error_code ignored;
        std::filesystem::remove_all(path, ignored);
    }
};

inline json input(const std::string& name, const json& layout, const std::vector<int64_t>& shape) {
    return {{"name", name}, {"dtype", "uint8"}, {"input_type", "image"}, {"layout", layout}, {"shape", shape}, {"preprocessing", json::object()}};
}
inline json runtimeDependencies(const std::string& registration) {
    const json library = {{"runtime", "dsp"}, {"path", "dsp.so"}}, package = {{"registration", registration}, {"implementations", json::array({library})}};
    return {{"snpe_udo", json::array({package})}};
}
inline json configOf(const std::string& modelPath, const json& inputs = json::array()) {
    return {{"config_version", "1.1"}, {"model", {{"metadata", {{"name", "law"}, {"path", modelPath}}}, {"inputs", inputs}, {"outputs", json::array()}}}};
}
inline Bytes bytesOf(const std::string& text) {
    return {text.begin(), text.end()};
}
inline Files filesOf(const json& config, const Bytes& model = {1, 0, 2}) {
    return {{"config.json", bytesOf(config.dump())}, {config["model"]["metadata"]["path"], model}};
}
inline Bytes pack(const Files& files, const Setup& format = archive_write_set_format_ustar, const Setup& filter = {}) {
    Bytes bytes(1 << 20);
    size_t size = 0;
    std::unique_ptr<struct archive, decltype(&archive_write_free)> writer(archive_write_new(), &archive_write_free);
    if(filter) filter(writer.get());
    format(writer.get());
    REQUIRE(archive_write_open_memory(writer.get(), bytes.data(), bytes.size(), &size) == ARCHIVE_OK);
    for(const auto& [name, data] : files) {
        std::unique_ptr<struct archive_entry, decltype(&archive_entry_free)> entry(archive_entry_new(), &archive_entry_free);
        archive_entry_set_pathname(entry.get(), name.c_str());
        archive_entry_set_filetype(entry.get(), AE_IFREG);
        archive_entry_set_perm(entry.get(), 0644);
        archive_entry_set_size(entry.get(), static_cast<la_int64_t>(data.size()));
        REQUIRE(archive_write_header(writer.get(), entry.get()) == ARCHIVE_OK);
        REQUIRE(archive_write_data(writer.get(), data.data(), data.size()) == la_ssize_t(data.size()));
    }
    REQUIRE(archive_write_close(writer.get()) == ARCHIVE_OK);
    bytes.resize(size);
    return bytes;
}
inline void write(const std::filesystem::path& path, const Bytes& bytes) {
    std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
}
inline dai::NNArchive loaded(const Bytes& packed) {
    const TempFolder folder;
    write(folder.path / "archive", packed);
    return dai::NNArchive(folder.path / "archive");
}
inline Bytes rvc2Blob() {
    Bytes b(132);
    b[52] = 9709 & 0xFF, b[53] = 9709 >> 8, b[60] = 6;
    return b;
}
inline Bytes rvc3Blob() {
    return {0x18, 0, 0, 0, 'B', 'L', 'O', 'B'};
}
