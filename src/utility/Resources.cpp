#include "Resources.hpp"

#include <fmt/ranges.h>
#include <fmt/std.h>

#include <algorithm>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <unordered_set>

#include "archive.h"
#include "archive_entry.h"
#include "depthai/device/BoardConfig.hpp"
#include "depthai/utility/Checksum.hpp"
#include "depthai/utility/Serialization.hpp"
#include "spdlog/details/os.h"
#include "spdlog/fmt/chrono.h"
#include "spdlog/spdlog.h"
#include "utility/ArchiveUtil.hpp"
#include "utility/Environment.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"
#include "utility/Platform.hpp"
#include "utility/ProcessLocal.hpp"
#include "utility/spdlog-fmt.hpp"

#ifdef DEPTHAI_RVC2_FIRMWARE_SHA256
    #include <openssl/sha.h>
#endif

extern "C" {
#include "bspatch/bspatch.h"
}

#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES
    #include "cmrc/cmrc.hpp"
CMRC_DECLARE(depthai);
#endif

namespace dai {

namespace fs = std::filesystem;

TarXzAccessor::TarXzAccessor(const std::vector<std::uint8_t>& tarGzFile) {
    struct archive* archive = archive_read_new();
    assert(archive != nullptr);

    auto err = archive_read_support_format_tar(archive);  // Support for tar format
    if(err != ARCHIVE_OK) {
        throw std::runtime_error(fmt::format("Could not open tar format: {}", archive_error_string(archive)));
    }

    err = archive_read_support_filter_xz(archive);  // Support for xz compression
    if(err != ARCHIVE_OK) {
        throw std::runtime_error(fmt::format("Could not open xz filter: {}", archive_error_string(archive)));
    }

    int r = archive_read_open_memory(archive, tarGzFile.data(), tarGzFile.size());
    if(r != ARCHIVE_OK) {
        throw std::runtime_error("Could not open archive file");
    }

    struct archive_entry* entry;
    while(archive_read_next_header(archive, &entry) == ARCHIVE_OK) {
        std::string path = archive_entry_pathname(entry);
        std::vector<std::uint8_t> fileData;

        const size_t entrySize = archive_entry_size(entry);
        fileData.resize(entrySize);
        archive_read_data(archive, fileData.data(), fileData.size());

        resourceMap[path] = std::move(fileData);
    }

    archive_read_free(archive);
}

std::optional<std::vector<std::uint8_t>> TarXzAccessor::getFile(const std::string& path) const {
    auto it = resourceMap.find(path);
    if(it != resourceMap.end()) {
        return it->second;  // Return the file data
    }
    return std::nullopt;  // Return empty optional if file not found
}

TarXzAccessor Resources::getEmbeddedVisualizer() const {
#ifdef DEPTHAI_EMBED_FRONTEND
    auto fs = cmrc::depthai::get_filesystem();
    constexpr static auto FILE_NAME = "depthai-visualizer-" DEPTHAI_VISUALIZER_VERSION ".tar.xz";
    if(!fs.exists(FILE_NAME)) {
        throw std::runtime_error("Visualizer not found in embedded resources");
    }
    auto visualizerTarGz = fs.open(FILE_NAME);
    std::vector<std::uint8_t> visualizerTarGzData(visualizerTarGz.begin(), visualizerTarGz.end());

    return TarXzAccessor(visualizerTarGzData);
#else
    throw std::runtime_error("Visualizer not embedded in resources");
#endif
}

static std::vector<std::uint8_t> createPrebootHeader(const std::vector<uint8_t>& payload, uint32_t magic1, uint32_t magic2);

constexpr static auto CMRC_DEPTHAI_DEVICE_TAR_XZ = "depthai-device-fwp-" DEPTHAI_DEVICE_VERSION ".tar.xz";

constexpr static auto DEPTHAI_CMD_OPENVINO_UNIVERSAL_PATH = "depthai-device-openvino-universal-" DEPTHAI_DEVICE_VERSION ".cmd";
constexpr static auto MAIN_FW_PATH = DEPTHAI_CMD_OPENVINO_UNIVERSAL_PATH;
constexpr static auto MAIN_FW_VERSION = OpenVINO::VERSION_UNIVERSAL;

constexpr static auto DEPTHAI_CMD_OPENVINO_2020_4_PATCH_PATH = "depthai-device-openvino-2020.4-" DEPTHAI_DEVICE_VERSION ".patch";
constexpr static auto DEPTHAI_CMD_OPENVINO_2021_1_PATCH_PATH = "depthai-device-openvino-2021.1-" DEPTHAI_DEVICE_VERSION ".patch";
constexpr static auto DEPTHAI_CMD_OPENVINO_2021_2_PATCH_PATH = "depthai-device-openvino-2021.2-" DEPTHAI_DEVICE_VERSION ".patch";
constexpr static auto DEPTHAI_CMD_OPENVINO_2021_3_PATCH_PATH = "depthai-device-openvino-2021.3-" DEPTHAI_DEVICE_VERSION ".patch";

#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES
static std::vector<std::vector<std::uint8_t>> readEmbeddedTarXz(const char* cmrcPath, const std::vector<const char*>& paths) {
    const auto start = std::chrono::steady_clock::now();
    auto tarXz = cmrc::depthai::get_filesystem().open(cmrcPath);
    struct archive* aPtr = archive_read_new();
    DAI_CHECK_IN(aPtr);
    dai::utility::ArchiveUtil archive(aPtr);
    archive_read_support_filter_xz(archive.getA());
    archive_read_support_format_tar(archive.getA());
    int r = archive_read_open_memory(archive.getA(), tarXz.begin(), tarXz.size());
    if(r != ARCHIVE_OK) {
        throw std::runtime_error(fmt::format("Could not open embedded tar.xz. Returned {}", r));
    }

    std::vector<std::vector<std::uint8_t>> files(paths.size());
    std::vector<bool> read(paths.size(), false);
    size_t remaining = paths.size();
    struct archive_entry* entry = nullptr;
    while(remaining > 0 && (r = archive_read_next_header(archive.getA(), &entry)) == ARCHIVE_OK) {
        const std::string name = archive_entry_pathname(entry);
        const size_t i = std::find(paths.begin(), paths.end(), name) - paths.begin();
        if(i == paths.size() || read[i]) continue;
        archive.readEntry(entry, files[i]);
        read[i] = true;
        --remaining;
    }
    if(remaining > 0) {
        std::vector<const char*> missing;
        for(size_t i = 0; i < paths.size(); ++i) {
            if(!read[i]) missing.push_back(paths[i]);
        }
        const char* error = r == ARCHIVE_EOF ? nullptr : archive_error_string(archive.getA());
        throw std::runtime_error(fmt::format(
            "Could not read {} from embedded archive '{}': {}", fmt::join(missing, ", "), cmrcPath, error != nullptr ? error : "not in the archive"));
    }
    logger::debug("Resources - unpacked {} from '{}' in {}",
                  fmt::join(paths, ", "),
                  cmrcPath,
                  std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - start));
    return files;
}

    #ifdef DEPTHAI_RVC2_FIRMWARE_SHA256
static void pruneFirmwareCache(const fs::path& directory) {
    std::error_code ec;
    if(!fs::is_directory(fs::symlink_status(directory, ec))) return;
    const auto staleBefore = fs::file_time_type::clock::now() - std::chrono::hours(24);
    for(fs::directory_iterator entry(directory, ec), end; !ec && entry != end; entry.increment(ec)) {
        std::error_code entryError;
        if(!fs::is_regular_file(entry->symlink_status(entryError))) continue;
        const auto name = platform::pathToUtf8String(entry->path().filename());
        const bool oldFirmware = name.size() == 68 && name.compare(64, 4, ".cmd") == 0 && name.find_first_not_of("0123456789abcdef") == 64;
        const bool staleTemporary = name.compare(0, 5, ".tmp-") == 0 && entry->last_write_time(entryError) < staleBefore && !entryError;
        if(oldFirmware || staleTemporary) {
            fs::remove(entry->path(), entryError);
            if(entryError) logger::debug("Resources - could not remove old firmware cache entry {}: {}", entry->path(), entryError.message());
        }
    }
}

static void storeCachedFirmware(const fs::path& path, const std::vector<std::uint8_t>& bytes) {
    std::error_code ec;
    const auto parent = path.parent_path();
    fs::create_directories(parent, ec);
    if(ec || !fs::is_directory(fs::symlink_status(parent, ec))) {
        logger::debug("Resources - could not use firmware cache directory {}: {}", parent, ec ? ec.message() : "not a directory");
        return;
    }

    static std::atomic<std::uint64_t> sequence{0};
    const auto temporary = parent / fmt::format(".tmp-{}-{}", utility::currentProcessId(), sequence.fetch_add(1, std::memory_order_relaxed));
        #ifdef _WIN32
    std::FILE* out = nullptr;
    const auto openError = _wfopen_s(&out, temporary.c_str(), L"wbx");
        #else
    std::FILE* out = std::fopen(temporary.c_str(), "wbx");
    const auto openError = out ? 0 : errno;
        #endif
    if(openError != 0) {
        logger::debug("Resources - could not create firmware cache file {}: {}", temporary, std::error_code(openError, std::generic_category()).message());
        return;
    }
    const bool written = std::fwrite(bytes.data(), 1, bytes.size(), out) == bytes.size();
    const bool closed = std::fclose(out) == 0;
    if(written && closed) {
        fs::rename(temporary, path, ec);
        if(!ec) {
            pruneFirmwareCache(parent);
            return;
        }
        logger::debug("Resources - could not publish firmware cache file {}: {}", path, ec.message());
    } else {
        logger::debug("Resources - could not {} firmware cache file {}", written ? "close" : "write", temporary);
    }
    fs::remove(temporary, ec);
}
    #endif

static std::vector<std::uint8_t> readUniversalFirmware() {
    #ifdef DEPTHAI_RVC2_FIRMWARE_SHA256
    fs::path cachePath;
    try {
        cachePath = platform::getDaiCacheDir() / "firmware" / "universal.cmd";
    } catch(const fs::filesystem_error& e) {
        logger::debug("Resources - could not locate firmware cache directory: {}", e.what());
    }
    if(!cachePath.empty()) {
        try {
            auto bytes = platform::readBinaryFile(cachePath, DEPTHAI_RVC2_FIRMWARE_SIZE);
            unsigned char hash[SHA256_DIGEST_LENGTH];
            if(SHA256(bytes.data(), bytes.size(), hash) && fmt::format("{:02x}", fmt::join(hash, "")) == DEPTHAI_RVC2_FIRMWARE_SHA256) {
                pruneFirmwareCache(cachePath.parent_path());
                logger::debug("Resources - loaded {} from disk cache", MAIN_FW_PATH);
                return bytes;
            }
            logger::debug("Resources - discarding firmware cache hit at {}: SHA-256 mismatch", cachePath);
        } catch(const std::ios_base::failure& e) {
            logger::debug("Resources - skipping firmware cache: {}", e.what());
        }
    }
    auto files = readEmbeddedTarXz(CMRC_DEPTHAI_DEVICE_TAR_XZ, {MAIN_FW_PATH});
    if(!cachePath.empty()) storeCachedFirmware(cachePath, files.front());
    return std::move(files.front());
    #else
    return std::move(readEmbeddedTarXz(CMRC_DEPTHAI_DEVICE_TAR_XZ, {MAIN_FW_PATH}).front());
    #endif
}
#endif

std::vector<std::uint8_t> Resources::getDeviceFirmware(Device::Config config, fs::path pathToMvcmd) const {
#ifndef DEPTHAI_ENABLE_DEVICE_FW
    throw std::invalid_argument("DepthAI compiled without support for MyriadX Device FW");
#endif

    std::vector<std::uint8_t> finalFwBinary;

    fs::path finalFwBinaryPath;
    if(!pathToMvcmd.empty()) {
        finalFwBinaryPath = pathToMvcmd;
    }
    fs::path fwBinaryPath = utility::getEnvAs<fs::path>("DEPTHAI_DEVICE_BINARY", "");
    if(!fwBinaryPath.empty()) {
        finalFwBinaryPath = fwBinaryPath;
    }
    if(!finalFwBinaryPath.empty()) {
        std::ifstream stream(finalFwBinaryPath, std::ios::binary);
        if(!stream.is_open()) {
            // Throw an error
            // TODO(themarpe) - Unify exceptions into meaningful groups
            throw std::runtime_error(
                fmt::format("File at path {}{} doesn't exist.", finalFwBinaryPath, !fwBinaryPath.empty() ? " pointed to by DEPTHAI_DEVICE_BINARY" : ""));
        }
        logger::warn("Overriding firmware: {}", finalFwBinaryPath);
        finalFwBinary = std::vector<std::uint8_t>(std::istreambuf_iterator<char>(stream), {});
    } else {
#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES

        auto& version = config.version;
        std::unordered_set<OpenVINO::Version> deprecatedVersions(
            {OpenVINO::VERSION_2020_4, OpenVINO::VERSION_2021_1, OpenVINO::VERSION_2021_2, OpenVINO::VERSION_2021_3});

        if(deprecatedVersions.count(version)) {
            logger::warn("OpenVINO {} is deprecated!", OpenVINO::getVersionName(version));
        }

        const char* patchPath = nullptr;
        switch(version) {
            case OpenVINO::VERSION_2020_3:
                throw std::runtime_error(fmt::format("OpenVINO {} is not available anymore", OpenVINO::getVersionName(version)));
                break;

            case OpenVINO::VERSION_2020_4:
                patchPath = DEPTHAI_CMD_OPENVINO_2020_4_PATCH_PATH;
                break;

            case OpenVINO::VERSION_2021_1:
                patchPath = DEPTHAI_CMD_OPENVINO_2021_1_PATCH_PATH;
                break;

            case OpenVINO::VERSION_2021_2:
                patchPath = DEPTHAI_CMD_OPENVINO_2021_2_PATCH_PATH;
                break;

            case OpenVINO::VERSION_2021_3:
                patchPath = DEPTHAI_CMD_OPENVINO_2021_3_PATCH_PATH;
                break;

            case OpenVINO::VERSION_2021_4:
            case OpenVINO::VERSION_2022_1:
            case MAIN_FW_VERSION:
                break;
        }

        if(patchPath) {
            const auto files = readEmbeddedTarXz(CMRC_DEPTHAI_DEVICE_TAR_XZ, {MAIN_FW_PATH, patchPath});
            const auto& depthaiBinary = files[0];
            logger::debug("Patching OpenVINO FW version from {} to {}", OpenVINO::getVersionName(MAIN_FW_VERSION), OpenVINO::getVersionName(version));
            const auto& depthaiPatch = files[1];

            int64_t patchedSize = bspatch_mem_get_newsize(depthaiPatch.data(), depthaiPatch.size());
            if(patchedSize < 0) throw std::runtime_error("Invalid OpenVINO FW patch");

            std::vector<std::uint8_t> tmpDepthaiBinary{};
            tmpDepthaiBinary.resize(patchedSize);

            int error = bspatch_mem(depthaiBinary.data(), depthaiBinary.size(), depthaiPatch.data(), depthaiPatch.size(), tmpDepthaiBinary.data());

            if(error != 0) {
                throw std::runtime_error(fmt::format(
                    "Error while patching OpenVINO FW version from {} to {}", OpenVINO::getVersionName(MAIN_FW_VERSION), OpenVINO::getVersionName(version)));
            }

            finalFwBinary = std::move(tmpDepthaiBinary);
        } else {
            finalFwBinary = readUniversalFirmware();
        }

#else
        throw std::runtime_error("DepthAI compiled without embedded MyriadX Device FW resources. Provide firmware with DEPTHAI_DEVICE_BINARY or pathToMvcmd.");
#endif
    }

    auto prebootPayload = utility::serialize(config.board);
    auto prebootHeader = createPrebootHeader(prebootPayload, BOARD_CONFIG_MAGIC1, BOARD_CONFIG_MAGIC2);
    finalFwBinary.insert(finalFwBinary.begin(), prebootHeader.begin(), prebootHeader.end());

    return finalFwBinary;
}

constexpr static auto CMRC_DEPTHAI_BOOTLOADER_TAR_XZ = "depthai-bootloader-fwp-" DEPTHAI_BOOTLOADER_VERSION ".tar.xz";
constexpr static auto DEVICE_BOOTLOADER_USB_PATH = "depthai-bootloader-usb.cmd";
constexpr static auto DEVICE_BOOTLOADER_ETH_PATH = "depthai-bootloader-eth.cmd";

std::vector<std::uint8_t> Resources::getBootloaderFirmware(dai::bootloader::Type type) const {
#ifndef DEPTHAI_ENABLE_DEVICE_BOOTLOADER_FW
    throw std::invalid_argument("DepthAI compiled without support for MyriadX Device Bootloader FW");
#endif

    std::string blEnvVar;
    if(type == dai::bootloader::Type::USB) {
        blEnvVar = "DEPTHAI_BOOTLOADER_BINARY_USB";
    } else if(type == dai::bootloader::Type::NETWORK) {
        blEnvVar = "DEPTHAI_BOOTLOADER_BINARY_ETH";
    }
    fs::path blBinaryPath = utility::getEnvAs<fs::path>(blEnvVar, "");
    if(!blBinaryPath.empty()) {
        std::ifstream stream(blBinaryPath, std::ios::binary);
        if(!stream.is_open()) {
            // Throw an error
            // TODO(themarpe) - Unify exceptions into meaningful groups
            throw std::runtime_error(fmt::format("File at path {} pointed to by {} doesn't exist.", blBinaryPath, blEnvVar));
        }
        logger::warn("Overriding bootloader {}: {}", blEnvVar, blBinaryPath);
        return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(stream), {});
    }

    switch(type) {
        case dai::bootloader::Type::AUTO:
            throw std::invalid_argument("DeviceBootloader::Type::AUTO not allowed, when getting bootloader firmware.");
            break;

        case dai::bootloader::Type::USB:
#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES
            return std::move(readEmbeddedTarXz(CMRC_DEPTHAI_BOOTLOADER_TAR_XZ, {DEVICE_BOOTLOADER_USB_PATH})[0]);
#else
            throw std::runtime_error(
                "DepthAI compiled without embedded MyriadX Device Bootloader FW resources. Provide firmware with DEPTHAI_BOOTLOADER_BINARY_USB.");
#endif
            break;

        case dai::bootloader::Type::NETWORK:
#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES
            return std::move(readEmbeddedTarXz(CMRC_DEPTHAI_BOOTLOADER_TAR_XZ, {DEVICE_BOOTLOADER_ETH_PATH})[0]);
#else
            throw std::runtime_error(
                "DepthAI compiled without embedded MyriadX Device Bootloader FW resources. Provide firmware with DEPTHAI_BOOTLOADER_BINARY_ETH.");
#endif
            break;

        default:
            throw std::invalid_argument("Invalid Bootloader Type specified.");
            break;
    }
}

#ifdef DEPTHAI_ENABLE_DEVICE_RVC3_FW
constexpr static auto CMRC_DEPTHAI_DEVICE_KB_FWP_TAR_XZ = "depthai-device-kb-fwp-" DEPTHAI_DEVICE_RVC3_VERSION ".tar.xz";
#endif

#ifdef DEPTHAI_ENABLE_DEVICE_RVC4_FW
constexpr static auto CMRC_DEPTHAI_DEVICE_RVC4_FWP_TAR_XZ = "depthai-device-rvc4-fwp-" DEPTHAI_DEVICE_RVC4_VERSION ".tar.xz";
#endif

std::vector<std::uint8_t> Resources::getDeviceRVC3Fwp() const {
#ifndef DEPTHAI_ENABLE_DEVICE_RVC3_FW
    throw std::invalid_argument("DepthAI compiled without support for RVC3 Device FW");
#else
    return getDeviceFwp(CMRC_DEPTHAI_DEVICE_KB_FWP_TAR_XZ, "DEPTHAI_DEVICE_KB_FWP");
#endif
}

std::vector<std::uint8_t> Resources::getDeviceRVC4Fwp() const {
#ifndef DEPTHAI_ENABLE_DEVICE_RVC4_FW
    throw std::invalid_argument("DepthAI compiled without support for RVC4 Device FW");
#else
    return getDeviceFwp(CMRC_DEPTHAI_DEVICE_RVC4_FWP_TAR_XZ, "DEPTHAI_DEVICE_RVC4_FWP");
#endif
}

std::vector<std::uint8_t> Resources::getDeviceFwp(const std::string& fwPath, const std::string& envPath) const {
    std::string pathToFwp;

    fs::path finalFwpPath;
    if(!pathToFwp.empty()) {
        finalFwpPath = pathToFwp;
    }

    fs::path fwpPathEnv = utility::getEnvAs<std::string>(envPath, "");
    if(!fwpPathEnv.empty()) {
        finalFwpPath = fwpPathEnv;
        logger::warn("Overriding device fwp: {}", finalFwpPath);
    }

    if(!finalFwpPath.empty()) {
        std::ifstream stream(finalFwpPath, std::ios::binary);
        if(!stream.is_open()) {
            // Throw an error
            // TODO(themarpe) - Unify exceptions into meaningful groups
            throw std::runtime_error(fmt::format("File at path {} doesn't exist.", finalFwpPath));
        }
        return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(stream), {});
    } else {
#ifdef DEPTHAI_RESOURCE_COMPILED_BINARIES
        auto fs = cmrc::depthai::get_filesystem();
        auto tarXz = fs.open(fwPath);
        return {tarXz.begin(), tarXz.end()};
#else
        (void)fwPath;
        throw std::runtime_error(fmt::format("DepthAI compiled without embedded device FWP resources. Provide firmware with {}.", envPath));
#endif
    }
}

Resources& Resources::getInstance() {
    static Resources instance;  // Guaranteed to be destroyed, instantiated on first use.
    return instance;
}

std::vector<std::uint8_t> Resources::getDeviceFirmware(bool usb2Mode, OpenVINO::Version version) const {
    Device::Config cfg;
    if(usb2Mode) {
        cfg.board.usb.maxSpeed = UsbSpeed::HIGH;
    } else {
        cfg.board.usb.maxSpeed = Device::DEFAULT_USB_SPEED;
    }
    cfg.version = version;

    return getDeviceFirmware(cfg);
}

std::vector<std::uint8_t> createPrebootHeader(const std::vector<uint8_t>& payload, uint32_t magic1, uint32_t magic2) {
    // clang-format off
    const std::uint8_t HEADER[] = {77, 65, 50, 120,
                                   // WD Protection
                                   // TODO(themarpe) - expose timings
                                   0x9A, 0xA8, 0x00, 0x32, 0x20, 0xAD, 0xDE, 0xD0, 0xF1,
                                   0x9A, 0x9C, 0x00, 0x32, 0x20, 0xFF, 0xFF, 0xFF, 0xFF,
                                   0x9A, 0xA8, 0x00, 0x32, 0x20, 0xAD, 0xDE, 0xD0, 0xF1,
                                   0x9A, 0xA4, 0x00, 0x32, 0x20, 0x01, 0x00, 0x00, 0x00,
                                   0x8A,
                                   static_cast<uint8_t>((magic1 >> 0) & 0xFF),
                                   static_cast<uint8_t>((magic1 >> 8) & 0xFF),
                                   static_cast<uint8_t>((magic1 >> 16) & 0xFF),
                                   static_cast<uint8_t>((magic1 >> 24) & 0xFF)};
    // clang-format on

    std::vector<std::uint8_t> prebootHeader;

    prebootHeader.insert(prebootHeader.begin(), std::begin(HEADER), std::end(HEADER));

    std::size_t totalPayloadSize = payload.size() + sizeof(magic2) + sizeof(uint32_t) + sizeof(uint32_t);
    std::size_t toAddBytes = 0;
    if(totalPayloadSize % 4 != 0) {
        toAddBytes = 4 - (totalPayloadSize % 4);
    }
    std::size_t totalSize = totalPayloadSize + toAddBytes;
    std::size_t totalSizeWord = totalSize / 4;

    prebootHeader.push_back((totalSizeWord >> 0) & 0xFF);
    prebootHeader.push_back((totalSizeWord >> 8) & 0xFF);

    auto checksum = utility::checksum(payload.data(), payload.size());

    for(const auto& field : {magic2, checksum, static_cast<uint32_t>(payload.size())}) {
        for(int i = 0; i < 4; i++) {
            prebootHeader.push_back((field >> (i * 8)) & 0xFF);
        }
    }

    prebootHeader.insert(prebootHeader.end(), payload.begin(), payload.end());
    for(std::size_t i = 0; i < toAddBytes; i++) {
        prebootHeader.push_back(0x00);
    }

    return prebootHeader;
}

}  // namespace dai
