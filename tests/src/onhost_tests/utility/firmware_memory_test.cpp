#include <catch2/catch_all.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>

#ifndef _WIN32
    #include <sys/stat.h>
#endif
#ifdef __GLIBC__
    #include <malloc.h>
#endif

#include "../../helpers/rss.hpp"
#include "depthai/depthai.hpp"
#include "utility/Platform.hpp"
#include "utility/Resources.hpp"

using dai::test::rssAnonMiB;
namespace fs = std::filesystem;

namespace {

class FirmwareCacheDir {
   public:
    const fs::path path = dai::platform::getTempPath();

    FirmwareCacheDir() {
        if(const auto* env = std::getenv("DEPTHAI_CACHE_DIR")) previous = env;
        REQUIRE(setCacheDir(path.string().c_str()) == 0);
    }

    ~FirmwareCacheDir() {
        setCacheDir(previous ? previous->c_str() : nullptr);
        std::error_code ec;
        fs::remove_all(path, ec);
    }

   private:
    static int setCacheDir(const char* value) {
#ifdef _WIN32
        return ::_putenv_s("DEPTHAI_CACHE_DIR", value ? value : "");
#else
        return value ? ::setenv("DEPTHAI_CACHE_DIR", value, 1) : ::unsetenv("DEPTHAI_CACHE_DIR");
#endif
    }

    std::optional<std::string> previous;
};

#ifdef __linux__
void trimHeap() {
#ifdef __GLIBC__
    malloc_trim(0);
#endif
}
#endif

}  // namespace

#ifdef __linux__
TEST_CASE("the embedded firmware is not kept in memory after use") {
    if(dai::test::sanitized) SKIP("The sanitizer allocator keeps freed buffers in RSS");
    const FirmwareCacheDir cache;
    dai::initialize();
    trimHeap();
    const long before = rssAnonMiB();
    REQUIRE(!dai::Resources::getInstance().getDeviceFirmware(false).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::USB).empty());
    REQUIRE(!dai::Resources::getInstance().getBootloaderFirmware(dai::DeviceBootloader::Type::NETWORK).empty());
    trimHeap();
    const long after = rssAnonMiB();
    INFO("RssAnon " << before << " MiB before, " << after << " MiB after");
    REQUIRE(after - before < 20);  // the RVC2 firmware alone is 40 MiB
}
#endif

TEST_CASE("the patched OpenVINO firmware differs from the universal one") {
    if(std::getenv("DEPTHAI_DEVICE_BINARY")) SKIP("DEPTHAI_DEVICE_BINARY replaces the embedded firmware");
    const FirmwareCacheDir cache;
    const auto universal = dai::Resources::getInstance().getDeviceFirmware(false);
    const auto patched = dai::Resources::getInstance().getDeviceFirmware(false, dai::OpenVINO::VERSION_2021_3);
    REQUIRE(!patched.empty());
    const bool same = patched == universal;  // REQUIRE on the vectors would print 40 MiB of bytes on failure
    REQUIRE_FALSE(same);
}

TEST_CASE("the RVC2 firmware cache returns the embedded bytes and repairs invalid entries") {
    if(std::getenv("DEPTHAI_DEVICE_BINARY")) SKIP("DEPTHAI_DEVICE_BINARY replaces the embedded firmware");
    const FirmwareCacheDir cache;
    const auto cacheFolder = cache.path / "firmware";
    auto& resources = dai::Resources::getInstance();

    REQUIRE(static_cast<bool>(std::ofstream(cacheFolder)));
    const auto unpacked = resources.getDeviceFirmware(false);
    REQUIRE_FALSE(unpacked.empty());
    REQUIRE(fs::is_regular_file(cacheFolder));
    REQUIRE(fs::remove(cacheFolder));

    REQUIRE((resources.getDeviceFirmware(false) == unpacked));
    auto entry = fs::directory_iterator(cacheFolder);
    REQUIRE(entry != fs::directory_iterator());
    const auto cachedFile = entry->path();
    REQUIRE(++entry == fs::directory_iterator());
    const auto size = fs::file_size(cachedFile);
    REQUIRE(size > 1);

    SECTION("a hit leaves the existing file alone") {
        fs::last_write_time(cachedFile, fs::file_time_type::clock::now() - std::chrono::hours(24));
        const auto timestamp = fs::last_write_time(cachedFile);
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE((fs::last_write_time(cachedFile) == timestamp));
    }
    SECTION("a truncated file is replaced") {
        fs::resize_file(cachedFile, 1);
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE(fs::file_size(cachedFile) == size);
    }
    SECTION("a same-size corrupt file is replaced") {
        std::fstream file(cachedFile, std::ios::binary | std::ios::in | std::ios::out);
        const auto firstByte = file.get();
        REQUIRE(firstByte != EOF);
        file.seekp(0);
        file.put(static_cast<char>(firstByte ^ 1));
        file.close();
        REQUIRE(file.good());
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
    }
    SECTION("a directory is ignored and staging is cleaned up") {
        REQUIRE(fs::remove(cachedFile));
        REQUIRE(fs::create_directory(cachedFile));
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE(std::distance(fs::directory_iterator(cacheFolder), fs::directory_iterator()) == 1);
    }
    SECTION("a store removes old firmware and only stale temporary files") {
        const auto oldFirmware = cacheFolder / (std::string(64, 'a') + ".cmd");
        const auto staleTemporary = cacheFolder / ".tmp-100-0";
        const auto freshTemporary = cacheFolder / ".tmp-101-0";
        for(const auto& file : {oldFirmware, staleTemporary, freshTemporary}) {
            REQUIRE(static_cast<bool>(std::ofstream(file)));
        }
        fs::last_write_time(staleTemporary, fs::file_time_type::clock::now() - std::chrono::hours(48));
        REQUIRE(fs::remove(cachedFile));
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE_FALSE(fs::exists(oldFirmware));
        REQUIRE_FALSE(fs::exists(staleTemporary));
        REQUIRE(fs::exists(freshTemporary));
    }
    SECTION("a warm read removes temporary files that aged out after a store") {
        const auto temporary = cacheFolder / ".tmp-100-0";
        REQUIRE(static_cast<bool>(std::ofstream(temporary)));
        fs::last_write_time(temporary, fs::file_time_type::clock::now() - std::chrono::hours(48));
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE_FALSE(fs::exists(temporary));
    }
#ifndef _WIN32
    SECTION("a FIFO is ignored") {
        REQUIRE(fs::remove(cachedFile));
        REQUIRE(::mkfifo(cachedFile.c_str(), 0600) == 0);
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE(fs::is_regular_file(cachedFile));
    }
    SECTION("a symlink is ignored") {
        const auto realFile = cache.path / "firmware-copy.cmd";
        fs::rename(cachedFile, realFile);
        fs::create_symlink(realFile, cachedFile);
        REQUIRE((resources.getDeviceFirmware(false) == unpacked));
        REQUIRE(fs::is_regular_file(fs::symlink_status(cachedFile)));
    }
#endif
}
