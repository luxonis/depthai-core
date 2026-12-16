#include "ReplayCacheDevice.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "utility/DevicePaths.hpp"
#include "utility/ReplayArchive.hpp"
#include "utility/ReplayCacheIndex.hpp"
#include "utility/sha1.hpp"

namespace dai {
namespace gate {
namespace {

constexpr const char* kCacheDir = devicepaths::kReplayCache;
constexpr std::uint64_t kDefaultLimit = 32ull << 30;

using replay::CacheEntry;

struct DirectoryUpload {
    std::map<std::string, std::uint64_t> files;
    std::map<std::string, std::uint64_t> written;
    std::uint64_t writtenBytes = 0;
};

struct Book {
    replay::CacheIndex index;
    std::unordered_map<std::string, std::uint64_t> pendingBytes;
    std::unordered_map<std::string, int> pendingBucket;
    std::unordered_map<std::string, DirectoryUpload> pendingDirectories;
    std::unordered_set<std::string> pendingPrepared;
    std::unordered_map<std::string, std::uint64_t> pendingWritten;
    std::unordered_map<std::string, int> prepared;  // Holds that a build took before its run, per key
    std::unordered_set<std::string> started;        // Entries that a run armed
    bool cleaned = false;
};

Book gBook;
std::unordered_map<std::string, int> gScratchLeases;
std::mutex gMutex;

std::filesystem::path cacheDir() {
    return kCacheDir;
}

std::filesystem::path blobPath(const std::string& key) {
    return cacheDir() / replay::sanitizeReplayCacheKey(key);
}

std::filesystem::path partialPath(const std::string& key) {
    return cacheDir() / (replay::sanitizeReplayCacheKey(key) + ".partial");
}

std::uint64_t freeBytes() {
    return replay::freeBytes(cacheDir());
}

/// A hold of this firmware process. Holds of a process that ended are dropped when the index is read.
void arm(CacheEntry& entry) {
    entry.holds.push_back(replay::CacheHold{0, 0, replay::currentPid()});
}

bool disarm(CacheEntry& entry) {
    const auto pid = replay::currentPid();
    const auto own = std::find_if(entry.holds.begin(), entry.holds.end(), [&](const replay::CacheHold& hold) { return hold.pid == pid; });
    if(own == entry.holds.end()) return false;
    entry.holds.erase(own);
    return true;
}

CacheEntry ownedEntry(const std::string& key, ReplayCacheKind kind, const std::string& sourceHash, std::uint64_t sizeBytes) {
    CacheEntry entry;
    entry.key = key;
    entry.kind = kind;
    entry.sourceHash = sourceHash;
    entry.sizeBytes = sizeBytes;
    entry.lastUseMs = replay::nowMs();
    entry.ownsFiles = true;
    entry.relativePath = replay::sanitizeReplayCacheKey(key);
    return entry;
}

bool isScratchName(const std::string& name) {
    return name.rfind("pre_", 0) == 0 || name.rfind("unpack_", 0) == 0;
}

std::uint64_t fileBytes(const std::filesystem::path& path) {
    std::error_code error;
    if(!std::filesystem::is_regular_file(path, error) || error) return 0;
    const auto size = std::filesystem::file_size(path, error);
    if(error) return 0;
    return static_cast<std::uint64_t>(size);
}

std::uint64_t treeBytes(const std::filesystem::path& path) {
    std::error_code error;
    if(std::filesystem::is_regular_file(path, error) && !error) return fileBytes(path);
    if(error || !std::filesystem::is_directory(path)) return 0;
    std::uint64_t sum = 0;
    const auto options = std::filesystem::directory_options::skip_permission_denied;
    std::filesystem::recursive_directory_iterator cursor(path, options, error);
    const std::filesystem::recursive_directory_iterator end;
    while(!error && cursor != end) {
        sum += fileBytes(cursor->path());
        cursor.increment(error);
    }
    return sum;
}

struct ScratchDir {
    std::filesystem::path path;
    std::string name;
    std::uint64_t bytes = 0;
    std::filesystem::file_time_type mtime{};
};

std::vector<ScratchDir> scratchDirs() {
    std::vector<ScratchDir> dirs;
    std::error_code error;
    std::filesystem::directory_iterator cursor(cacheDir(), error);
    if(error) return dirs;
    const std::filesystem::directory_iterator end;
    for(; !error && cursor != end; cursor.increment(error)) {
        std::error_code entryError;
        if(!cursor->is_directory(entryError) || entryError) continue;
        const auto name = cursor->path().filename().string();
        if(!isScratchName(name)) continue;
        ScratchDir dir;
        dir.path = cursor->path();
        dir.name = name;
        dir.bytes = treeBytes(cursor->path());
        dir.mtime = std::filesystem::last_write_time(cursor->path(), entryError);
        dirs.push_back(std::move(dir));
    }
    return dirs;
}

std::string scratchHash(const std::string& name) {
    if(name.rfind("pre_", 0) == 0) return name.substr(4);
    if(name.rfind("unpack_", 0) == 0) return name.substr(7);
    return {};
}

bool scratchHeld(const std::string& name) {
    const auto lease = gScratchLeases.find(name);
    if(lease != gScratchLeases.end() && lease->second > 0) return true;
    const auto hash = scratchHash(name);
    if(hash.empty()) return false;
    for(const auto& entry : gBook.index.entries) {
        if(entry.holds.empty()) continue;
        if(entry.key == hash || entry.sourceHash == hash) return true;
    }
    return false;
}

std::uint64_t scratchBytes() {
    std::uint64_t sum = 0;
    for(const auto& dir : scratchDirs()) sum += dir.bytes;
    return sum;
}

// Decoded frame sets that are still being written. They are not evictable, and their bytes count against the limit.
std::uint64_t decodingBytes(const std::filesystem::path& committing) {
    std::uint64_t sum = 0;
    std::error_code error;
    std::filesystem::directory_iterator cursor(cacheDir(), error);
    if(error) return sum;
    const std::filesystem::directory_iterator end;
    for(; !error && cursor != end; cursor.increment(error)) {
        if(cursor->path().extension() != ".decoding" || cursor->path() == committing) continue;
        sum += treeBytes(cursor->path());
    }
    return sum;
}

std::uint64_t usedBytes(const std::filesystem::path& committing = {}) {
    std::uint64_t sum = 0;
    sum += gBook.index.usedBytes();
    sum += scratchBytes();
    sum += decodingBytes(committing);
    return sum;
}

[[noreturn]] void throwFit(std::uint64_t needed) {
    replay::throwCacheFit(needed, gBook.index.limitBytes, freeBytes());
}

CacheEntry* findEntry(const std::string& key) {
    return gBook.index.find(key);
}

void saveIndex() {
    gBook.index.save(cacheDir());
}

/// Reads the index. Entries whose files are gone are dropped; an index of an older firmware (no ownsFiles) owns its
/// folders. The first read of this process removes uploads and decodes that a previous process left unfinished.
void loadIndex() {
    std::filesystem::create_directories(cacheDir());
    if(!gBook.cleaned) {
        gBook.cleaned = true;
        for(const auto& file : std::filesystem::directory_iterator(cacheDir())) {
            const auto extension = file.path().extension();
            if(extension == ".partial" || extension == ".decoding") std::filesystem::remove_all(file.path());
        }
    }
    gBook.index = replay::CacheIndex::load(cacheDir(), kDefaultLimit);
    auto& entries = gBook.index.entries;
    for(auto& entry : entries) {
        if(!entry.ownsFiles && entry.externalPath.empty() && entry.relativePath.empty()) {
            entry.ownsFiles = true;
            entry.relativePath = replay::sanitizeReplayCacheKey(entry.key);
        }
    }
    entries.erase(std::remove_if(entries.begin(),
                                 entries.end(),
                                 [](const CacheEntry& entry) {
                                     return entry.key.empty() || (entry.ownsFiles && !std::filesystem::exists(cacheDir() / entry.relativePath));
                                 }),
                  entries.end());
}

/// The index under the cache lock, read again on each call: a host program on the device that uses this folder
/// (standalone) and the firmware see each other's entries.
class IndexScope {
   public:
    IndexScope() {
        loadIndex();
    }

   private:
    std::lock_guard<std::mutex> lock{gMutex};
    replay::CacheIndexLock fileLock{cacheDir()};
};

bool validFilename(const std::string& name) {
    return !name.empty() && name.front() != '.' && name.find_first_of("/\\") == std::string::npos && name.find('\0') == std::string::npos;
}

bool validHash(const std::string& hash) {
    return hash.size() == 40 && hash.find_first_not_of("0123456789abcdef") == std::string::npos;
}

CacheEntry* sourceAtPath(const std::string& pathString) {
    if(pathString.empty()) return nullptr;
    const std::filesystem::path path(pathString);
    const auto key = path.filename().string();
    return validHash(key) && blobPath(key) == path ? findEntry(key) : nullptr;
}

std::string hashNamed(const std::filesystem::path& path, const std::vector<std::string>& names) {
    std::vector<std::pair<std::string, std::filesystem::path>> files;
    for(const auto& name : names) files.emplace_back(name, path / name);
    return replay::sha1OfNamedFiles(files);
}

std::string hashDirectory(const std::filesystem::path& path, const std::map<std::string, std::uint64_t>& files) {
    std::vector<std::string> names;
    names.reserve(files.size());
    for(const auto& file : files) names.push_back(file.first);
    return hashNamed(path, names);
}

// committing: a .decoding folder that becomes the requested entry. Its bytes are the request, so they are not counted twice.
void ensureSpace(std::uint64_t sizeBytes, const std::filesystem::path& committing = {}) {
    auto needed = sizeBytes;
    auto diskNeeded = sizeBytes;
    for(const auto& pending : gBook.pendingBytes) {
        if(pending.second > std::numeric_limits<std::uint64_t>::max() - needed) throwFit(std::numeric_limits<std::uint64_t>::max());
        needed += pending.second;
        const auto directory = gBook.pendingDirectories.find(pending.first);
        if(directory != gBook.pendingDirectories.end())
            diskNeeded += pending.second - directory->second.writtenBytes;
        else if(gBook.pendingPrepared.count(pending.first) != 0)
            diskNeeded += pending.second - gBook.pendingWritten.at(pending.first);
        else
            diskNeeded += pending.second;
    }
    if(needed > gBook.index.limitBytes) throwFit(needed);
    auto protectedBytes = needed;
    for(const auto& entry : gBook.index.entries) {
        if(entry.holds.empty()) continue;
        if(entry.sizeBytes > std::numeric_limits<std::uint64_t>::max() - protectedBytes) throwFit(std::numeric_limits<std::uint64_t>::max());
        protectedBytes += entry.sizeBytes;
    }
    for(const auto& dir : scratchDirs()) {
        if(!scratchHeld(dir.name)) continue;
        if(dir.bytes > std::numeric_limits<std::uint64_t>::max() - protectedBytes) throwFit(std::numeric_limits<std::uint64_t>::max());
        protectedBytes += dir.bytes;
    }
    const auto decoding = decodingBytes(committing);
    if(decoding > std::numeric_limits<std::uint64_t>::max() - protectedBytes) throwFit(std::numeric_limits<std::uint64_t>::max());
    protectedBytes += decoding;
    if(protectedBytes > gBook.index.limitBytes) throwFit(protectedBytes);
    while(usedBytes(committing) > gBook.index.limitBytes - needed || diskNeeded > freeBytes()) {
        const auto dirs = scratchDirs();
        const ScratchDir* scratchVictim = nullptr;
        for(const auto& dir : dirs) {
            if(scratchHeld(dir.name)) continue;
            if(scratchVictim == nullptr || dir.mtime < scratchVictim->mtime) scratchVictim = &dir;
        }
        if(scratchVictim != nullptr) {
            const auto path = scratchVictim->path;
            std::error_code error;
            std::filesystem::remove_all(path, error);
            if(std::filesystem::exists(path)) throwFit(needed);
            continue;
        }
        const auto victim = gBook.index.victim();
        if(!victim) throwFit(needed);
        gBook.index.eraseUnit(cacheDir(), *victim);
        saveIndex();
    }
}

void noteUpload(const std::string& hash, std::uint64_t done, std::uint64_t total) {
    if(total == 0) return;
    spdlog::warn("Replay upload {} {}/{} bytes", hash, done, total);
}

/// Removes one entry and the files it owns.
void eraseEntry(const std::string& key) {
    auto& entries = gBook.index.entries;
    for(const auto& entry : entries) {
        if(entry.key != key || !entry.ownsFiles) continue;
        std::error_code error;
        std::filesystem::remove_all(cacheDir() / entry.relativePath, error);
    }
    entries.erase(std::remove_if(entries.begin(), entries.end(), [&](const CacheEntry& entry) { return entry.key == key; }), entries.end());
}

std::tuple<bool, std::string, std::uint64_t> acquireSource(CacheEntry& entry) {
    const auto result = std::make_tuple(true, blobPath(entry.key).string(), entry.sizeBytes);
    const auto previous = entry;
    arm(entry);
    entry.lastUseMs = replay::nowMs();
    try {
        saveIndex();
    } catch(...) {
        entry = previous;
        throw;
    }
    ++gBook.prepared[entry.key];
    return result;
}

void beginFileUpload(const std::string& hash, std::uint64_t totalBytes) {
    if(!validHash(hash)) throw std::runtime_error("Replay cache invalid source hash");
    if(findEntry(hash) != nullptr) throw std::runtime_error("Replay cache upload already exists");
    if(gBook.pendingBytes.count(hash) != 0) throw std::runtime_error("Replay cache upload already started");
    std::filesystem::remove_all(blobPath(hash));  // An unindexed blob from a process that died after rename and before the index write is replaceable.
    ensureSpace(totalBytes);
    std::filesystem::create_directories(cacheDir());
    std::error_code error;
    std::filesystem::remove_all(partialPath(hash), error);
    {
        std::ofstream created(partialPath(hash), std::ios::binary | std::ios::trunc);
        if(!created) throw std::runtime_error("Replay cache upload cannot be created");
    }
    std::filesystem::resize_file(partialPath(hash), totalBytes);
    gBook.pendingBytes[hash] = totalBytes;
    gBook.pendingBucket[hash] = 0;
    gBook.pendingWritten[hash] = 0;
}

}  // namespace

std::tuple<std::uint64_t, std::uint64_t, std::vector<std::tuple<std::string, std::int32_t, std::string, std::uint64_t, std::int64_t, bool>>> replayCacheInfo() {
    IndexScope scope;
    std::vector<std::tuple<std::string, std::int32_t, std::string, std::uint64_t, std::int64_t, bool>> rows;
    rows.reserve(gBook.index.entries.size());
    for(const auto& entry : gBook.index.entries) {
        rows.emplace_back(entry.key, static_cast<std::int32_t>(entry.kind), entry.sourceHash, entry.sizeBytes, entry.lastUseMs, !entry.holds.empty());
    }
    return {gBook.index.limitBytes, usedBytes(), std::move(rows)};
}

void replayCacheSetLimit(std::uint64_t bytes) {
    IndexScope scope;
    const auto previous = gBook.index.limitBytes;
    gBook.index.limitBytes = bytes;
    try {
        saveIndex();
    } catch(...) {
        gBook.index.limitBytes = previous;
        throw;
    }
}

void replayCacheEnsure(std::uint64_t bytes) {
    IndexScope scope;
    ensureSpace(bytes);
}

void replayCacheAcquireScratch(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    if(!isScratchName(name) || name.find('/') != std::string::npos || name.find('\\') != std::string::npos) {
        throw std::runtime_error("Replay cache scratch name is invalid");
    }
    auto& count = gScratchLeases[name];
    if(count == std::numeric_limits<int>::max()) throw std::runtime_error("Replay cache hold count overflow");
    ++count;
}

void replayCacheReleaseScratch(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gScratchLeases.find(name);
    if(found == gScratchLeases.end()) return;
    if(found->second > 0) --found->second;
    if(found->second <= 0) gScratchLeases.erase(found);
}

int replayCacheScratchHolders(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gScratchLeases.find(name);
    return found == gScratchLeases.end() ? 0 : found->second;
}

void replayCacheClear() {
    IndexScope scope;
    std::vector<CacheEntry> kept;
    for(const auto& entry : gBook.index.entries) {
        if(!entry.holds.empty()) {
            kept.push_back(entry);
            continue;
        }
        std::error_code error;
        if(entry.ownsFiles) std::filesystem::remove_all(cacheDir() / entry.relativePath, error);
    }
    for(const auto& dir : scratchDirs()) {
        if(scratchHeld(dir.name)) continue;
        std::error_code error;
        std::filesystem::remove_all(dir.path, error);
    }
    gBook.index.entries = std::move(kept);
    saveIndex();
}

std::tuple<bool, std::string, std::uint64_t> replayCacheQuery(const std::string& hash) {
    IndexScope scope;
    auto* entry = findEntry(hash);
    if(entry == nullptr || !std::filesystem::exists(blobPath(hash))) return {false, {}, 0};
    entry->lastUseMs = replay::nowMs();
    saveIndex();
    return {true, blobPath(hash).string(), entry->sizeBytes};
}

void replayCacheBegin(const std::string& hash, std::uint64_t totalBytes) {
    IndexScope scope;
    beginFileUpload(hash, totalBytes);
}

std::tuple<bool, std::string, std::uint64_t> replayCachePrepareFile(const std::string& hash, std::uint64_t totalBytes) {
    IndexScope scope;
    if(!validHash(hash)) throw std::runtime_error("Replay cache invalid source hash");
    if(auto* entry = findEntry(hash)) {
        if(!std::filesystem::is_regular_file(blobPath(hash)) || entry->sizeBytes != totalBytes) throw std::runtime_error("Replay cache file differs");
        return acquireSource(*entry);
    }
    beginFileUpload(hash, totalBytes);
    gBook.pendingPrepared.insert(hash);
    return {false, blobPath(hash).string(), totalBytes};
}

std::tuple<bool, std::string, std::uint64_t> replayCacheBeginDirectory(const std::string& hash, const std::map<std::string, std::uint64_t>& files) {
    IndexScope scope;
    if(!validHash(hash)) throw std::runtime_error("Replay cache invalid directory hash");
    if(files.empty()) throw std::runtime_error("Replay cache directory manifest is empty");
    if(gBook.pendingBytes.count(hash) != 0) throw std::runtime_error("Replay cache upload already started");
    DirectoryUpload upload;
    upload.files = files;
    std::uint64_t total = 0;
    for(const auto& file : files) {
        if(!validFilename(file.first)) throw std::runtime_error("Replay cache invalid directory filename: " + file.first);
        if(file.second > std::numeric_limits<std::uint64_t>::max() - total) throw std::runtime_error("Replay cache directory size overflow");
        total += file.second;
        upload.written.emplace(file.first, 0);
    }
    if(auto* entry = findEntry(hash)) {
        if(!std::filesystem::is_directory(blobPath(hash)) || entry->sizeBytes != total) throw std::runtime_error("Replay cache directory manifest differs");
        return acquireSource(*entry);
    }
    std::filesystem::remove_all(blobPath(hash));
    ensureSpace(total);
    const auto partial = partialPath(hash);
    std::filesystem::remove_all(partial);
    try {
        std::filesystem::create_directories(partial);
        for(const auto& file : files) {
            std::ofstream output(partial / file.first, std::ios::binary | std::ios::trunc);
            if(!output) throw std::runtime_error("Replay cache directory file cannot be created: " + file.first);
        }
    } catch(...) {
        std::error_code error;
        std::filesystem::remove_all(partial, error);
        throw;
    }
    gBook.pendingBytes[hash] = total;
    gBook.pendingBucket[hash] = 0;
    gBook.pendingDirectories.emplace(hash, std::move(upload));
    return {false, blobPath(hash).string(), total};
}

void replayCacheWrite(const std::string& hash, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    IndexScope scope;
    const auto pending = gBook.pendingBytes.find(hash);
    if(pending == gBook.pendingBytes.end()) throw std::runtime_error("Replay cache upload was not started");
    if(gBook.pendingDirectories.count(hash) != 0) throw std::runtime_error("Replay cache directory upload requires a filename");
    if(offset > pending->second || bytes.size() > pending->second - offset) throw std::runtime_error("Replay cache upload exceeds the declared size");
    auto& written = gBook.pendingWritten.at(hash);
    if(gBook.pendingPrepared.count(hash) != 0 && offset != written) throw std::runtime_error("Replay cache file chunk is out of order");
    std::fstream output(partialPath(hash), std::ios::binary | std::ios::in | std::ios::out);
    if(!output) throw std::runtime_error("Replay cache upload cannot be written");
    output.seekp(static_cast<std::streamoff>(offset));
    output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    output.close();
    if(!output) throw std::runtime_error("Replay cache upload write failed");
    const auto done = offset + static_cast<std::uint64_t>(bytes.size());
    written = std::max(written, done);
    const auto total = pending->second;
    const int bucket = total == 0 ? 100 : static_cast<int>((done * 100) / total) / 10 * 10;
    auto& lastBucket = gBook.pendingBucket[hash];
    while(lastBucket + 10 <= bucket) {
        lastBucket += 10;
        noteUpload(hash, lastBucket >= 100 ? total : done, total);
    }
}

void replayCacheWriteFile(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    IndexScope scope;
    const auto pending = gBook.pendingDirectories.find(hash);
    if(pending == gBook.pendingDirectories.end()) throw std::runtime_error("Replay cache directory upload was not started");
    auto& upload = pending->second;
    const auto file = upload.files.find(filename);
    if(file == upload.files.end()) throw std::runtime_error("Replay cache directory file was not declared: " + filename);
    auto& written = upload.written.at(filename);
    if(offset != written || offset > file->second || bytes.size() > file->second - offset) {
        throw std::runtime_error("Replay cache directory chunk exceeds its file or is out of order");
    }
    std::fstream output(partialPath(hash) / filename, std::ios::binary | std::ios::in | std::ios::out);
    if(!output) throw std::runtime_error("Replay cache directory file cannot be written: " + filename);
    output.seekp(static_cast<std::streamoff>(offset));
    output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    output.close();
    if(!output) throw std::runtime_error("Replay cache directory write failed: " + filename);
    written += static_cast<std::uint64_t>(bytes.size());
    upload.writtenBytes += static_cast<std::uint64_t>(bytes.size());
    const auto total = gBook.pendingBytes.at(hash);
    const auto done = upload.writtenBytes;
    const int bucket = total == 0 ? 100 : static_cast<int>(static_cast<long double>(done) * 100 / total) / 10 * 10;
    auto& lastBucket = gBook.pendingBucket.at(hash);
    while(lastBucket + 10 <= bucket) {
        lastBucket += 10;
        noteUpload(hash, lastBucket >= 100 ? total : done, total);
    }
}

void replayCacheCommit(const std::string& hash) {
    IndexScope scope;
    const auto pending = gBook.pendingBytes.find(hash);
    if(pending == gBook.pendingBytes.end()) throw std::runtime_error("Replay cache upload was not started");
    const auto expected = pending->second;
    const auto partial = partialPath(hash);
    const auto clearPending = [&] {
        gBook.pendingBytes.erase(hash);
        gBook.pendingBucket.erase(hash);
        gBook.pendingDirectories.erase(hash);
        gBook.pendingPrepared.erase(hash);
        gBook.pendingWritten.erase(hash);
    };
    try {
        const auto directory = gBook.pendingDirectories.find(hash);
        std::string actual;
        if(directory != gBook.pendingDirectories.end()) {
            for(const auto& file : directory->second.files) {
                const auto path = partial / file.first;
                if(directory->second.written.at(file.first) != file.second || !std::filesystem::is_regular_file(std::filesystem::symlink_status(path))
                   || std::filesystem::file_size(path) != file.second) {
                    throw std::runtime_error("Replay cache directory upload is incomplete: " + file.first);
                }
            }
            actual = hashDirectory(partial, directory->second.files);
            if(actual != hash && directory->second.files.size() == 2) {
                std::vector<std::string> reversed;
                reversed.reserve(2);
                for(const auto& file : directory->second.files) reversed.push_back(file.first);
                std::reverse(reversed.begin(), reversed.end());
                const auto paired = hashNamed(partial, reversed);
                if(paired == hash) actual = paired;
            }
        } else {
            if(gBook.pendingPrepared.count(hash) != 0 && gBook.pendingWritten.at(hash) != expected)
                throw std::runtime_error("Replay cache upload is incomplete");
            if(std::filesystem::file_size(partial) != expected) throw std::runtime_error("Replay cache upload is incomplete");
            actual = replay::sha1OfFile(partial);
        }
        if(actual != hash) throw std::runtime_error("Replay cache hash mismatch: expected " + hash + ", got " + actual);
        std::filesystem::rename(partial, blobPath(hash));
        auto entry = ownedEntry(hash, ReplayCacheKind::SOURCE, hash, expected);
        const bool prepared = directory != gBook.pendingDirectories.end() || gBook.pendingPrepared.count(hash) != 0;
        if(prepared) arm(entry);
        gBook.index.entries.push_back(std::move(entry));
        try {
            saveIndex();
            if(prepared) gBook.prepared[hash] = 1;
        } catch(...) {
            gBook.index.entries.pop_back();
            std::error_code error;
            std::filesystem::remove_all(blobPath(hash), error);
            throw;
        }
        clearPending();
    } catch(...) {
        clearPending();
        std::error_code error;
        std::filesystem::remove_all(partial, error);
        throw;
    }
    spdlog::info("Replay cache upload {} {} bytes", hash, expected);
}

void replayCacheAbort(const std::string& hash) {
    IndexScope scope;
    gBook.pendingBytes.erase(hash);
    gBook.pendingBucket.erase(hash);
    gBook.pendingDirectories.erase(hash);
    gBook.pendingPrepared.erase(hash);
    gBook.pendingWritten.erase(hash);
    std::error_code error;
    std::filesystem::remove_all(partialPath(hash), error);
}

void releaseHold(const std::string& key) {
    auto* entry = findEntry(key);
    if(entry == nullptr || !disarm(*entry)) return;
    if(auto prepared = gBook.prepared.find(key); prepared != gBook.prepared.end() && prepared->second > 0) --prepared->second;
    if(!entry->holds.empty()) return;
    const bool remove = gBook.started.count(key) != 0 && !entry->persistent;
    gBook.started.erase(key);
    gBook.prepared.erase(key);
    if(!remove) return;
    eraseEntry(key);
}

void replayCacheRelease(const std::vector<std::string>& keys) {
    IndexScope scope;
    for(const auto& key : keys) releaseHold(key);
    saveIndex();
}

void replayCacheMarkPersistent(const std::string& hash, const std::string& metadataPath) {
    if(hash.empty() && metadataPath.empty()) return;
    IndexScope scope;
    const auto mark = [](CacheEntry* entry) {
        if(entry == nullptr) return;
        entry->persistent = true;
        entry->lastUseMs = replay::nowMs();
    };
    mark(findEntry(hash));
    if(auto* metadata = sourceAtPath(metadataPath); metadata != nullptr && metadata->key != hash) mark(metadata);
    saveIndex();
}

std::vector<std::string> replayCacheArm(const std::string& hash, const std::string& metadataPath) {
    if(hash.empty() && metadataPath.empty()) return {};
    IndexScope scope;
    std::vector<std::string> runHolds;
    const auto armRun = [&](CacheEntry* entry) {
        if(entry == nullptr) return;
        const bool source = entry->kind != ReplayCacheKind::DECODED;
        auto& prepared = gBook.prepared[entry->key];
        if(prepared > 0) {
            --prepared;  // The hold of the build becomes the hold of the run; a source also gets a run hold
            if(source) arm(*entry);
        } else {
            arm(*entry);
        }
        gBook.started.insert(entry->key);
        entry->lastUseMs = replay::nowMs();
        if(source) runHolds.push_back(entry->key);
    };
    armRun(findEntry(hash));
    if(auto* metadata = sourceAtPath(metadataPath); metadata != nullptr && metadata->key != hash) armRun(metadata);
    saveIndex();
    return runHolds;
}

std::string replayCacheContentHash(const std::string& absolutePath) {
    const std::filesystem::path path(absolutePath);
    if(std::filesystem::is_directory(path)) {
        std::map<std::string, std::uint64_t> files;
        for(const auto& entry : std::filesystem::directory_iterator(path)) {
            const auto name = entry.path().filename().string();
            if(name.empty() || name.front() == '.') continue;
            if(!entry.is_regular_file()) continue;
            files.emplace(name, static_cast<std::uint64_t>(entry.file_size()));
        }
        if(files.empty()) throw std::runtime_error("Replay cache directory is empty");
        return hashDirectory(path, files);
    }
    return replay::sha1OfFile(path);
}

std::string replayCacheDecodedKey(const std::string& sourceHash, const std::string& identity) {
    SHA1 hash;
    const char zero = 0;
    hash.update(sourceHash.data(), sourceHash.size());
    hash.update(&zero, 1);
    hash.update(identity.data(), identity.size());
    return hash.final();
}

std::tuple<bool, std::string> replayCacheLookup(const std::string& key) {
    IndexScope scope;
    auto* entry = findEntry(key);
    if(entry == nullptr || !std::filesystem::exists(blobPath(key))) return {false, {}};
    entry->lastUseMs = replay::nowMs();
    saveIndex();
    return {true, blobPath(key).string()};
}

void replayCacheHold(const std::string& key) {
    if(!validHash(key)) return;
    IndexScope scope;
    auto* entry = findEntry(key);
    if(entry == nullptr) return;
    arm(*entry);
    entry->lastUseMs = replay::nowMs();
    saveIndex();
    ++gBook.prepared[key];
}

void replayCacheCommitDecoded(const std::string& key, const std::string& sourceHash, std::uint64_t sizeBytes, const std::string& directory, bool persistent) {
    IndexScope scope;
    if(!validHash(key)) throw std::runtime_error("Replay cache invalid decoded key");
    if(findEntry(key) != nullptr) throw std::runtime_error("Replay cache decoded entry already exists");
    const std::filesystem::path source(directory);
    if(!std::filesystem::is_directory(source)) throw std::runtime_error("Replay cache decoded directory is missing");
    ensureSpace(sizeBytes, source);
    const auto destination = blobPath(key);
    std::filesystem::remove_all(destination);
    std::filesystem::rename(source, destination);
    auto entry = ownedEntry(key, ReplayCacheKind::DECODED, sourceHash, sizeBytes);
    entry.persistent = persistent;
    arm(entry);
    gBook.index.entries.push_back(std::move(entry));
    try {
        saveIndex();
    } catch(...) {
        gBook.index.entries.pop_back();
        std::error_code error;
        std::filesystem::remove_all(destination, error);
        throw;
    }
    gBook.prepared[key] = 1;
}

bool replayCacheDropIdle(const std::string& key) {
    if(!validHash(key)) return false;
    IndexScope scope;
    auto* entry = findEntry(key);
    if(entry == nullptr) return true;
    if(gBook.started.count(key) != 0 || !entry->holds.empty()) return false;
    eraseEntry(key);
    gBook.prepared.erase(key);
    saveIndex();
    return true;
}

void replayCacheDropUnstarted(const std::string& key) {
    if(!validHash(key)) return;
    IndexScope scope;
    auto* entry = findEntry(key);
    if(entry == nullptr || gBook.started.count(key) != 0) return;
    eraseEntry(key);
    gBook.prepared.erase(key);
    saveIndex();
}

}  // namespace gate
}  // namespace dai
