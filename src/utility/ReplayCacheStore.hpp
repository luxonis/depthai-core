#pragma once

#include <cstdint>
#include <filesystem>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "depthai/utility/ReplayCache.hpp"

namespace dai {
namespace replay {

constexpr std::uint64_t kDefaultCacheLimit = 32ull << 30;
constexpr std::uint64_t kRpcHolder = ~0ull;

struct CacheSlotRequest {
    std::string key;
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    std::string sourceHash;
    std::uint64_t sizeBytes = 0;
    bool ownsFiles = false;
    bool singleFile = false;
    std::filesystem::path externalPath;
};

struct CacheSlot {
    bool hit = false;
    std::filesystem::path path;
    std::vector<std::string> logs;
};

void useDeviceReplayCache(bool firmware);
std::filesystem::path replayCacheDirectory();
std::filesystem::path cacheEntryPath(const std::string& key);
std::string cacheKeyAtPath(const std::string& path);

CacheSlot beginCacheEntry(std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent, const CacheSlotRequest& request);
std::filesystem::path commitCacheEntry(std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent, const CacheSlotRequest& request);
void abortCacheEntry(const std::string& key);
void reserveCacheBytes(const std::string& key, std::uint64_t totalBytes);
void ensureCacheSpace(std::uint64_t bytes);

std::optional<std::pair<std::filesystem::path, std::uint64_t>> lookupCacheEntry(const std::string& key);
void holdCacheEntry(const std::string& key, std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent);
void releaseCacheEntries(const std::vector<std::string>& keys, std::uint64_t nodeId, std::uint64_t token);
void releaseReplayNode(std::uint64_t nodeId, std::uint64_t token);
bool dropIdleCacheEntry(const std::string& key);

ReplayCacheInfo readCacheInfo();
void writeCacheLimit(std::uint64_t bytes);
void clearCache();

void acquireCacheScratch(const std::string& name);
void releaseCacheScratch(const std::string& name);
int cacheScratchHolders(const std::string& name);

std::tuple<bool, std::string, std::uint64_t> prepareCacheUpload(const std::string& hash, std::uint64_t totalBytes, bool hold);
std::tuple<bool, std::string, std::uint64_t> prepareCacheDirectoryUpload(const std::string& hash, const std::map<std::string, std::uint64_t>& files);
void writeCacheUpload(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);
void commitCacheUpload(const std::string& hash);
void abortCacheUpload(const std::string& hash);

std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files);
std::string sha1OfFile(const std::filesystem::path& path);
std::string sha1OfDirectory(const std::filesystem::path& directory);
std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata);
std::string cacheContentHash(const std::filesystem::path& path);
std::string decodedCacheKey(const std::string& sourceHash, const std::string& identity);

}  // namespace replay
}  // namespace dai
