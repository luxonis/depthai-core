#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dai {

/**
 * Where a replay source is stored.
 * HOST paths are relative to the process working directory. DEVICE paths must be absolute.
 */
enum class ReplaySourceLocation : std::int32_t {
    /// Path relative to the process working directory.
    HOST = 0,
    /// Absolute path on the device.
    DEVICE = 1
};

/**
 * STREAM decodes during the run. PRE_DECODE decodes every frame before the pipeline starts.
 */
enum class ReplayDecodeMode : std::int32_t {
    /// Decode frames during the run.
    STREAM = 0,
    /// Decode every frame before the pipeline starts.
    PRE_DECODE = 1
};

/// A cache entry is either the source or a pre-decoded frame set.
enum class ReplayCacheKind : std::int32_t {
    /// The uploaded source.
    SOURCE = 0,
    /// A pre-decoded frame set.
    DECODED = 1
};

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
    /// Cache limit in bytes.
    std::uint64_t limitBytes = 0;
    /// Bytes occupied by the entries.
    std::uint64_t usedBytes = 0;
    /// Entries in the cache.
    std::vector<ReplayCacheEntry> entries;
};

}  // namespace dai
