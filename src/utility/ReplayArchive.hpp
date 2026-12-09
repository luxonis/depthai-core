#pragma once

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace dai {
namespace replay {

struct ArchiveListing {
    std::uint64_t entryBytes = 0;
    std::filesystem::path extractedRoot;
};

// Shared by host replay and firmware; has no image-decoder or protobuf dependency.
// Extracts regular files and directories, rejecting paths and link targets that escape.
ArchiveListing extractReplayArchive(const std::filesystem::path& archive, const std::filesystem::path& destination);

std::uint64_t archivePayloadBytes(const std::filesystem::path& archive);

// Select a frame directory or a single media file, unwrapping enclosing directories.
std::filesystem::path selectReplayArchiveSource(const std::filesystem::path& root);

struct NamedArchiveEntry {
    enum class Kind { MISSING, VIDEO, FRAMES, MCAP };
    Kind kind = Kind::MISSING;
    std::string archiveEntry;
    std::string path;
    std::string extension;
    bool hasMetadata = false;
    std::string metadataPath;
    std::vector<std::string> frames;
};

NamedArchiveEntry selectNamedArchiveEntry(const std::vector<std::string>& entries, const std::string& name, bool metadataOnly);

std::filesystem::path uniqueReplayTempDirectory();

// Read .dai_closed_<stream> in the directory and its parent. Throw when the first line is "open".
void rejectOpenDaiRecording(const std::filesystem::path& directory, const std::string& stream);

// True for an empty path, an absolute path, a root name, or a ".." component.
bool escapesArchive(const std::filesystem::path& path);

// Lowercased extension. ".tar.gz" and ".tar.xz" stay one extension.
std::string lowerExtension(const std::filesystem::path& path);

bool isArchiveName(const std::filesystem::path& path);

// Cache directory entry. Keeps alnum, '_', '-', and '.'; replaces every other byte with '_'.
// Throws when the key is empty.
std::string sanitizeReplayCacheKey(const std::string& key);

struct FrameFileName {
    std::string prefix;
    std::string extension;
    std::int64_t sequence = 0;
};

// A .dai, .jpg, .jpeg, or .png whose stem ends in _<digits>. .jpeg is reported as .jpg.
// Empty when the name is not a frame file. Throws std::out_of_range when the sequence does not fit in int64.
std::optional<FrameFileName> classifyFrameFileName(const std::string& filename);

}  // namespace replay
}  // namespace dai
