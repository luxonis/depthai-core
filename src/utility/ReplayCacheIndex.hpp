#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "depthai/utility/ReplayCache.hpp"

namespace dai {
namespace replay {

struct CacheHold {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    std::int64_t pid = 0;
};

struct CacheEntry {
    std::string key;
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    std::string sourceHash;  // The unit: eviction removes all entries of one source together
    std::uint64_t sizeBytes = 0;
    std::int64_t lastUseMs = 0;
    bool persistent = false;
    std::uint64_t createdToken = 0;
    bool ownsFiles = false;    // Its files are in the cache folder, at relativePath
    std::string relativePath;  // Of an entry that owns its files
    std::string externalPath;  // Of an entry that points at the user's files
    std::int64_t ownerPid = 0;
    std::vector<CacheHold> holds;

    std::string unit() const {
        return sourceHash.empty() ? key : sourceHash;
    }
};

struct CacheIndex {
    std::uint64_t limitBytes = 0;
    std::vector<CacheEntry> entries;

    static CacheIndex load(const std::filesystem::path& dir, std::uint64_t defaultLimit);
    void save(const std::filesystem::path& dir) const;
    CacheEntry* find(const std::string& key);
    std::uint64_t usedBytes() const;
    std::optional<std::string> victim(const std::string& keep = {}) const;
    void eraseUnit(const std::filesystem::path& dir, const std::string& unit);
};

class CacheIndexLock {
   public:
    explicit CacheIndexLock(const std::filesystem::path& dir);
    ~CacheIndexLock();
    CacheIndexLock(const CacheIndexLock&) = delete;
    CacheIndexLock& operator=(const CacheIndexLock&) = delete;

   private:
#if defined(_WIN32)
    void* handle = nullptr;
#else
    int fd = -1;
#endif
};

[[noreturn]] void throwCacheFit(std::uint64_t needed, std::uint64_t limit, std::uint64_t freeSpace);
std::uint64_t freeBytes(const std::filesystem::path& dir);
std::int64_t nowMs();
std::int64_t currentPid();
bool processAlive(std::int64_t pid);

std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files);
std::string sha1OfFile(const std::filesystem::path& path);
std::string sha1OfDirectory(const std::filesystem::path& directory);
std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata);

}  // namespace replay
}  // namespace dai
