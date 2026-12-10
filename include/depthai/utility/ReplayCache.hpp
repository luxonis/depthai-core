#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dai {

/**
 * Where a replay source is stored.
 * HOST paths are relative to the process working directory. DEVICE paths must be absolute.
 */
enum class ReplaySourceLocation : std::int32_t { HOST = 0, DEVICE = 1 };

/**
 * STREAM decodes during the run. PRE_DECODE decodes every frame before the pipeline starts.
 */
enum class ReplayDecodeMode : std::int32_t { STREAM = 0, PRE_DECODE = 1 };

/// A cache entry is either the source or a pre-decoded frame set.
enum class ReplayCacheKind : std::int32_t { SOURCE = 0, DECODED = 1 };

/**
 * One replay-cache entry.
 * `key` is internal. `sourceHash` is lowercase hexadecimal SHA-1.
 */
struct ReplayCacheEntry {
    /** Internal cache key. */
    std::string key;
    /** SOURCE for the uploaded recording, DECODED for a pre-decoded frame set. */
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    /** Lowercase hexadecimal SHA-1 of the source. */
    std::string sourceHash;
    /** Bytes occupied by this entry. */
    std::uint64_t sizeBytes = 0;
    /** Unix time in milliseconds of the last use. */
    std::int64_t lastUseMs = 0;
    /** True while a replay holds the entry. */
    bool inUse = false;
};

/// Limit, bytes in use, and the entries of one replay cache.
struct ReplayCacheInfo {
    std::uint64_t limitBytes = 0;
    std::uint64_t usedBytes = 0;
    std::vector<ReplayCacheEntry> entries;
};

}  // namespace dai

/*
 * Device cache RPC contract (implemented by RVC4 firmware, called by the host):
 *   replayCacheInfo -> (limitBytes, usedBytes, rows of (key, kind, sourceHash, sizeBytes, lastUseMs, inUse))
 *   replayCacheSetLimit(uint64_t)
 *   replayCacheClear()
 *   replayCacheQuery(hash) -> (present, devicePath, sizeBytes)
 *   replayCacheBegin(hash, totalBytes)
 *   replayCachePrepareFile(hash, totalBytes) -> (hit, devicePath, sizeBytes), holds the source until release
 *   replayCacheBeginDirectory(hash, map of direct filenames to sizes) -> (hit, devicePath, sizeBytes), also holds the source
 *   replayCacheWrite(hash, offset, bytes)
 *   replayCacheWriteFile(hash, filename, offset, bytes)
 *   replayCacheCommit(hash)
 *   replayCacheAbort(hash)
 *   replayCacheRelease(keys)
 *   replayCacheSourceSize(absolutePath) -> (width, height, fps)
 * A hash mismatch or an interrupted upload leaves no entry. Chunk size is 1 MiB.
 * Progress line: "Replay upload <hash> <done>/<total> bytes".
 */
