#include "ReplayArchive.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

#include "utility/ArchiveSession.hpp"

#ifndef _WIN32
    #include <unistd.h>
#else
    #include <stdio.h>
#endif

namespace dai {
namespace replay {

bool escapesArchive(const std::filesystem::path& path) {
    if(path.empty() || path.has_root_path()) return true;
    for(const auto& part : path) {
        if(part == "..") return true;
    }
    return false;
}

std::string lowerExtension(const std::filesystem::path& path) {
    auto ext = path.extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    auto lowered = path.filename().string();
    std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char character) { return static_cast<char>(std::tolower(character)); });
    if(lowered.size() >= 7 && lowered.compare(lowered.size() - 7, 7, ".tar.gz") == 0) return ".tar.gz";
    if(lowered.size() >= 7 && lowered.compare(lowered.size() - 7, 7, ".tar.xz") == 0) return ".tar.xz";
    return ext;
}

bool isArchiveName(const std::filesystem::path& path) {
    const auto ext = lowerExtension(path);
    return ext == ".tar" || ext == ".tgz" || ext == ".tar.gz" || ext == ".tar.xz";
}

std::string sanitizeReplayCacheKey(const std::string& key) {
    std::string cleaned;
    cleaned.reserve(key.size());
    for(const char character : key) {
        const auto asUnsigned = static_cast<unsigned char>(character);
        if(std::isalnum(asUnsigned) != 0 || character == '_' || character == '-' || character == '.')
            cleaned.push_back(character);
        else
            cleaned.push_back('_');
    }
    if(cleaned.empty()) throw std::runtime_error("Replay cache key is empty");
    return cleaned;
}

std::optional<FrameFileName> classifyFrameFileName(const std::string& filename) {
    if(filename.empty() || filename.front() == '.') return std::nullopt;
    auto ext = lowerExtension(filename);
    if(ext == ".jpeg") ext = ".jpg";
    if(ext != ".dai" && ext != ".jpg" && ext != ".png") return std::nullopt;
    const auto stem = std::filesystem::path(filename).stem().string();
    const auto split = stem.rfind('_');
    if(split == std::string::npos || split == 0 || split + 1 >= stem.size()) return std::nullopt;
    const auto seqText = stem.substr(split + 1);
    if(!std::all_of(seqText.begin(), seqText.end(), [](unsigned char character) { return std::isdigit(character) != 0; })) return std::nullopt;
    FrameFileName parsed;
    parsed.sequence = std::stoll(seqText);
    parsed.prefix = stem.substr(0, split);
    parsed.extension = std::move(ext);
    return parsed;
}

namespace {

std::filesystem::path memberPath(const char* name) {
    const std::filesystem::path path(name == nullptr ? "" : name);
    if(escapesArchive(path) || escapesArchive(path.lexically_normal())) throw std::runtime_error("ReplayVideo archive entry escapes: " + path.string());
    return path.lexically_normal();
}

void checkOutputPath(const std::filesystem::path& destination, const std::filesystem::path& relative) {
    auto path = destination;
    if(std::filesystem::is_symlink(std::filesystem::symlink_status(path))) throw std::runtime_error("ReplayVideo archive destination is a symlink");
    for(const auto& part : relative) {
        path /= part;
        if(std::filesystem::is_symlink(std::filesystem::symlink_status(path)))
            throw std::runtime_error("ReplayVideo archive entry is a symlink: " + relative.string());
    }
}

std::uint64_t extractFile(utility::ArchiveSession& session, const std::filesystem::path& output) {
    std::filesystem::create_directories(output.parent_path());
    std::ofstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out.open(output, std::ios::binary | std::ios::trunc);
    const auto total = session.readCurrentEntry([&](const char* data, std::size_t size) { out.write(data, static_cast<std::streamsize>(size)); });
    out.close();
    return total;
}

}  // namespace

ArchiveListing extractReplayArchive(const std::filesystem::path& archivePath, const std::filesystem::path& destination) {
    utility::ArchiveSession session(archivePath, "ReplayVideo archive");
    ArchiveListing listing;
    listing.extractedRoot = destination;
    session.forEachEntry([&](struct archive_entry* entry) {
        const auto name = memberPath(archive_entry_pathname(entry));
        const auto type = archive_entry_filetype(entry);
        const auto* link = archive_entry_symlink(entry);
        if(link == nullptr) link = archive_entry_hardlink(entry);
        if(link != nullptr) {
            memberPath(link);
            return;
        }
        checkOutputPath(destination, name);
        const auto output = destination / name;
        if(type == AE_IFDIR)
            std::filesystem::create_directories(output);
        else if(type == AE_IFREG)
            listing.entryBytes += extractFile(session, output);
    });
    return listing;
}

std::uint64_t archivePayloadBytes(const std::filesystem::path& archive) {
    utility::ArchiveSession session(archive, "ReplayVideo archive");
    std::uint64_t sum = 0;
    session.forEachEntry([&](struct archive_entry* entry) {
        if(archive_entry_filetype(entry) == AE_IFREG && archive_entry_size(entry) > 0) sum += static_cast<std::uint64_t>(archive_entry_size(entry));
    });
    return sum;
}

std::filesystem::path selectReplayArchiveSource(const std::filesystem::path& root) {
    auto directory = root;
    while(std::filesystem::is_directory(directory)) {
        std::vector<std::filesystem::path> directories;
        std::vector<std::filesystem::path> videos;
        std::vector<std::filesystem::path> metadata;
        bool frames = false;
        for(const auto& entry : std::filesystem::directory_iterator(directory)) {
            const auto name = entry.path().filename().string();
            if(name.empty() || name.front() == '.' || entry.is_symlink()) continue;
            if(entry.is_directory()) directories.push_back(entry.path());
            if(!entry.is_regular_file()) continue;
            const auto ext = lowerExtension(entry.path());
            if(ext == ".dai" || ext == ".jpg" || ext == ".jpeg" || ext == ".png") frames = true;
            if(ext == ".mp4" || ext == ".avi") videos.push_back(entry.path());
            if(ext == ".mcap") metadata.push_back(entry.path());
        }
        if(frames && videos.empty()) return directory;
        if(!frames && videos.size() == 1) return videos.front();
        if(!frames && videos.empty() && directories.empty() && metadata.size() == 1) return metadata.front();
        if(!frames && videos.empty() && directories.size() == 1) {
            directory = directories.front();
            continue;
        }
        throw std::runtime_error("ReplayVideo archive needs one source or setArchiveEntry: " + directory.string());
    }
    return directory;
}

namespace {

std::string normalizeEntryName(std::string path) {
    std::replace(path.begin(), path.end(), '\\', '/');
    while(path.rfind("./", 0) == 0) path.erase(0, 2);
    return path;
}

bool hasFile(const std::vector<std::string>& names, const std::string& path) {
    return std::find(names.begin(), names.end(), path) != names.end();
}

bool directoryPresent(const std::vector<std::string>& names, const std::string& entry) {
    const auto prefix = entry + "/";
    for(const auto& name : names) {
        if(name.rfind(prefix, 0) == 0) return true;
    }
    return false;
}

struct FramePick {
    bool valid = false;
    bool blocked = false;
    std::string extension;
    std::vector<std::string> frames;
};

FramePick pickFrames(const std::vector<std::string>& names, const std::string& entry) {
    FramePick pick;
    const auto prefix = entry + "/";
    std::set<std::string> prefixes;
    std::set<std::string> extensions;
    std::set<std::int64_t> seen;
    std::vector<std::pair<std::int64_t, std::string>> frames;
    for(const auto& name : names) {
        if(name.rfind(prefix, 0) != 0) continue;
        const auto file = name.substr(prefix.size());
        if(file.empty() || file.find('/') != std::string::npos || file.front() == '.') continue;
        std::optional<FrameFileName> parsed;
        try {
            parsed = classifyFrameFileName(file);
        } catch(const std::exception&) {
            pick.blocked = true;
            return pick;
        }
        if(!parsed) continue;
        if(!seen.insert(parsed->sequence).second) {
            pick.blocked = true;
            return pick;
        }
        prefixes.insert(parsed->prefix);
        extensions.insert(parsed->extension);
        frames.emplace_back(parsed->sequence, name);
    }
    if(frames.empty()) return pick;
    if(prefixes.size() != 1 || extensions.size() != 1) {
        pick.blocked = true;
        return pick;
    }
    std::sort(frames.begin(), frames.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    pick.valid = true;
    pick.extension = *extensions.begin();
    pick.frames.reserve(frames.size());
    for(const auto& frame : frames) pick.frames.push_back(frame.second);
    return pick;
}

enum class AttemptKind { MISS, BLOCKED, HIT };

struct Attempt {
    AttemptKind kind = AttemptKind::MISS;
    NamedArchiveEntry entry;
};

Attempt selectAt(const std::vector<std::string>& names, const std::string& entry, bool metadataOnly) {
    Attempt result;
    if(metadataOnly) {
        const auto mcap = entry + ".mcap";
        if(!hasFile(names, mcap)) return result;
        result.kind = AttemptKind::HIT;
        result.entry.kind = NamedArchiveEntry::Kind::MCAP;
        result.entry.archiveEntry = entry;
        result.entry.path = mcap;
        result.entry.extension = ".mcap";
        return result;
    }
    if(directoryPresent(names, entry)) {
        const auto frames = pickFrames(names, entry);
        if(!frames.valid) {
            result.kind = AttemptKind::BLOCKED;
            return result;
        }
        result.kind = AttemptKind::HIT;
        result.entry.kind = NamedArchiveEntry::Kind::FRAMES;
        result.entry.archiveEntry = entry;
        result.entry.path = entry;
        result.entry.extension = frames.extension;
        result.entry.frames = frames.frames;
        const auto mcap = entry + ".mcap";
        if(hasFile(names, mcap)) {
            result.entry.hasMetadata = true;
            result.entry.metadataPath = mcap;
        }
        return result;
    }
    for(const char* ext : {".mp4", ".avi", ".mcap"}) {
        const auto path = entry + ext;
        if(!hasFile(names, path)) continue;
        result.kind = AttemptKind::HIT;
        result.entry.archiveEntry = entry;
        result.entry.path = path;
        result.entry.extension = ext;
        if(std::string(ext) == ".mcap") {
            result.entry.kind = NamedArchiveEntry::Kind::MCAP;
        } else {
            result.entry.kind = NamedArchiveEntry::Kind::VIDEO;
            const auto mcap = entry + ".mcap";
            if(hasFile(names, mcap)) {
                result.entry.hasMetadata = true;
                result.entry.metadataPath = mcap;
            }
        }
        return result;
    }
    return result;
}

std::optional<std::string> commonOuterUnder(const std::vector<std::string>& names, const std::string& prefix) {
    const auto lead = prefix.empty() ? std::string() : prefix + "/";
    std::string top;
    bool any = false;
    for(const auto& name : names) {
        if(!lead.empty() && name.rfind(lead, 0) != 0) continue;
        const auto rest = lead.empty() ? name : name.substr(lead.size());
        if(rest.empty()) continue;
        const auto slash = rest.find('/');
        if(slash == std::string::npos) return std::nullopt;
        const auto piece = rest.substr(0, slash);
        if(!any) {
            top = piece;
            any = true;
        } else if(top != piece) {
            return std::nullopt;
        }
    }
    if(!any) return std::nullopt;
    return top;
}

}  // namespace

NamedArchiveEntry selectNamedArchiveEntry(const std::vector<std::string>& entries, const std::string& name, bool metadataOnly) {
    std::vector<std::string> names;
    names.reserve(entries.size());
    for(const auto& entry : entries) {
        auto normalized = normalizeEntryName(entry);
        if(normalized.empty() || normalized.back() == '/') continue;
        names.push_back(std::move(normalized));
    }
    std::string prefix;
    auto attempt = selectAt(names, name, metadataOnly);
    while(attempt.kind == AttemptKind::MISS) {
        const auto outer = commonOuterUnder(names, prefix);
        if(!outer.has_value()) break;
        prefix = prefix.empty() ? *outer : prefix + "/" + *outer;
        attempt = selectAt(names, prefix + "/" + name, metadataOnly);
    }
    if(attempt.kind != AttemptKind::HIT) return NamedArchiveEntry{};
    return attempt.entry;
}

void rejectOpenDaiRecording(const std::filesystem::path& directory, const std::string& stream) {
    for(const auto& dir : {directory, directory.parent_path()}) {
        const auto marker = dir / (".dai_closed_" + stream);
        if(!std::filesystem::exists(marker)) continue;
        std::ifstream input(marker);
        std::string text;
        std::getline(input, text);
        while(!text.empty() && (text.back() == '\r' || text.back() == ' ')) text.pop_back();
        if(text == "open") throw std::runtime_error("ReplayVideo recording is still open: " + marker.string());
    }
}

std::filesystem::path uniqueReplayTempDirectory() {
#if defined(_WIN32)
    auto basePath = std::filesystem::temp_directory_path() / L"depthai_XXXXXX";
    auto baseStr = basePath.wstring();
    if(_wmktemp_s(baseStr.data(), baseStr.size() + 1) != 0 || !std::filesystem::create_directories(baseStr)) {
        throw std::runtime_error("Failed to create a unique temporary directory");
    }
    return std::filesystem::path(baseStr);
#else
    auto pattern = (std::filesystem::temp_directory_path() / "depthai_XXXXXX").string();
    std::vector<char> storage(pattern.begin(), pattern.end());
    storage.push_back('\0');
    if(mkdtemp(storage.data()) == nullptr) throw std::runtime_error("Failed to create a unique temporary directory");
    return std::filesystem::path(storage.data());
#endif
}

}  // namespace replay
}  // namespace dai
