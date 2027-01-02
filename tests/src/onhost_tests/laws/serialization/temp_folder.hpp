#pragma once
#include <filesystem>
#include <fstream>
#include <random>
namespace fs = std::filesystem;

namespace {
struct TempFolder {
    const fs::path path = fs::temp_directory_path() / ("saved-law-" + std::to_string(std::random_device{}()));
    TempFolder() {
        fs::create_directories(path);
    }
    TempFolder(const TempFolder&) = delete;
    TempFolder& operator=(const TempFolder&) = delete;
    ~TempFolder() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};
}  // namespace
