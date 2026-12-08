#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>

namespace dai {
namespace gate {

/// Rows are (key, kind, sourceHash, sizeBytes, lastUseMs, inUse).
std::tuple<std::uint64_t, std::uint64_t, std::vector<std::tuple<std::string, std::int32_t, std::string, std::uint64_t, std::int64_t, bool>>> replayCacheInfo();

void replayCacheSetLimit(std::uint64_t bytes);
void replayCacheClear();

/// Rejects when `bytes` more would pass the limit. Does not record a pending upload.
void replayCacheEnsure(std::uint64_t bytes);

/// A live replay holds the real pre_* or unpack_* directory name until the node is destroyed.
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

/// TR-1 hash of a file or directory that stays where it is. Does not create an entry.
std::string replayCacheContentHash(const std::string& absolutePath);

/// 64-hex key for one pre-decoded set. `identity` is output type and size.
std::string replayCacheDecodedKey(const std::string& sourceHash, const std::string& identity);

/// (hit, directory). A hit updates lastUse and does not take a hold.
std::tuple<bool, std::string> replayCacheLookup(const std::string& key);

/// One use of an existing entry, so eviction will not remove it before run() arms it.
void replayCacheHold(const std::string& key);

/// Moves `directory` into the cache and records a DECODED entry. `persistent` keeps it after release.
void replayCacheCommitDecoded(const std::string& key,
                              const std::string& sourceHash,
                              std::uint64_t sizeBytes,
                              const std::string& directory,
                              bool persistent);

/// Removes a decoded entry that build() committed and run() never armed.
void replayCacheDropUnstarted(const std::string& key);

/// Removes an entry nobody is holding. Returns false when a hold or run() still owns it.
bool replayCacheDropIdle(const std::string& key);

/// (width, height, fps) of an absolute path already on the device. fps is 0 when the container does not say.
std::tuple<int, int, double> replayCacheSourceSize(const std::string& absolutePath);

/// Remember that a committed upload should survive pipeline stop. Does not take a use count.
void replayCacheMarkPersistent(const std::string& hash, const std::string& metadataPath = {});

/**
 * Called when a replay node actually starts sending.
 * A source entry gains one run hold, separate from the prepare hold the host
 * releases at stop. The returned keys are that run hold; release them when
 * run() returns. A decoded entry is unchanged: its one hold is the run hold.
 * replayCacheRelease deletes a non-persistent entry only after it was armed,
 * so a check that fails before the run keeps the completed upload.
 */
std::vector<std::string> replayCacheArm(const std::string& hash, const std::string& metadataPath = {});

}  // namespace gate
}  // namespace dai
