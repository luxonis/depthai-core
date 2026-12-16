#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "depthai/utility/ReplayCache.hpp"

namespace dai {
// The replay cache index (index.json in the cache folder), shared by the host cache and the RVC4 firmware cache. One
// format and one lock: a host program on the device and the firmware can use the same folder.
namespace replay {

/// A replay node (or a firmware run) that uses an entry. A hold of a process that ended is dropped at load.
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

    /// Reads <dir>/index.json; a missing or unreadable index is empty. Holds of processes that ended are dropped.
    static CacheIndex load(const std::filesystem::path& dir, std::uint64_t defaultLimit);
    /// Writes <dir>/index.json through a temporary file.
    void save(const std::filesystem::path& dir) const;
    CacheEntry* find(const std::string& key);
    std::uint64_t usedBytes() const;
    /// The unit to evict next: least recently used, the larger one on a tie; never a unit with a hold or keep.
    std::optional<std::string> victim(const std::string& keep = {}) const;
    /// Removes the files that the entries of the unit own, and the entries.
    void eraseUnit(const std::filesystem::path& dir, const std::string& unit);
};

/// Exclusive lock of the cache folder (<dir>/.index.lock) between processes; it creates the folder.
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

/// SHA-1 of named files: for each, the name, a zero byte, then the bytes. A cache key; host and device must agree.
std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files);
std::string sha1OfFile(const std::filesystem::path& path);
/// The visible regular files of a folder, sorted by name.
std::string sha1OfDirectory(const std::filesystem::path& directory);
std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata);

}  // namespace replay
}  // namespace dai
