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

ArchiveListing extractReplayArchive(const std::filesystem::path& archive, const std::filesystem::path& destination);

std::uint64_t archivePayloadBytes(const std::filesystem::path& archive);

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

void rejectOpenDaiRecording(const std::filesystem::path& directory, const std::string& stream);

bool escapesArchive(const std::filesystem::path& path);

std::string lowerExtension(const std::filesystem::path& path);

bool isArchiveName(const std::filesystem::path& path);

std::string sanitizeReplayCacheKey(const std::string& key);

struct FrameFileName {
    std::string prefix;
    std::string extension;
    std::int64_t sequence = 0;
};

std::optional<FrameFileName> classifyFrameFileName(const std::string& filename);

}  // namespace replay
}  // namespace dai
