#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace dai {
namespace gate {

std::tuple<std::uint64_t, std::uint64_t, std::vector<std::tuple<std::string, std::int32_t, std::string, std::uint64_t, std::int64_t, bool>>> replayCacheInfo();

void replayCacheSetLimit(std::uint64_t bytes);
void replayCacheClear();

void replayCacheEnsure(std::uint64_t bytes);

void replayCacheAcquireScratch(const std::string& name);
void replayCacheReleaseScratch(const std::string& name);
int replayCacheScratchHolders(const std::string& name);

std::tuple<bool, std::string, std::uint64_t> replayCacheQuery(const std::string& hash);
void replayCacheBegin(const std::string& hash, std::uint64_t totalBytes);
std::tuple<bool, std::string, std::uint64_t> replayCachePrepareFile(const std::string& hash, std::uint64_t totalBytes);
std::tuple<bool, std::string, std::uint64_t> replayCacheBeginDirectory(const std::string& hash, const std::map<std::string, std::uint64_t>& files);
void replayCacheWrite(const std::string& hash, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);
void replayCacheWriteFile(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes);
void replayCacheCommit(const std::string& hash);
void replayCacheAbort(const std::string& hash);
void replayCacheRelease(const std::vector<std::string>& keys);

std::string replayCacheContentHash(const std::string& absolutePath);

std::string replayCacheDecodedKey(const std::string& sourceHash, const std::string& identity);

std::tuple<bool, std::string> replayCacheLookup(const std::string& key);

void replayCacheHold(const std::string& key);

void replayCacheCommitDecoded(const std::string& key,
                              const std::string& sourceHash,
                              std::uint64_t sizeBytes,
                              const std::string& directory,
                              bool persistent);

void replayCacheDropUnstarted(const std::string& key);

bool replayCacheDropIdle(const std::string& key);

std::tuple<int, int, double> replayCacheSourceSize(const std::string& absolutePath);

void replayCacheMarkPersistent(const std::string& hash, const std::string& metadataPath = {});

std::vector<std::string> replayCacheArm(const std::string& hash, const std::string& metadataPath = {});

}  // namespace gate
}  // namespace dai
