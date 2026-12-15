#include <algorithm>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <mutex>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>

#include "ReplayInternal.hpp"
#include "utility/Environment.hpp"
#include "utility/Platform.hpp"
#include "utility/sha1.hpp"

#if defined(_WIN32)
    #ifndef NOMINMAX
        #define NOMINMAX
    #endif
    #include <windows.h>
#else
    #include <fcntl.h>
    #include <signal.h>
    #include <sys/file.h>
    #include <unistd.h>
#endif

namespace dai {
namespace replay {
namespace {

struct Hold {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    std::int64_t pid = 0;
};

struct Entry {
    std::string key;
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    std::string sourceHash;
    std::uint64_t sizeBytes = 0;
    std::int64_t lastUseMs = 0;
    bool persistent = false;
    std::uint64_t createdToken = 0;
    bool ownsFiles = false;
    std::string relativePath;
    std::string externalPath;
    std::int64_t ownerPid = 0;
    std::vector<Hold> holds;
};

struct Index {
    std::uint64_t limitBytes = kDefaultCacheLimit;
    std::vector<Entry> entries;
};

std::mutex gMutex;
std::condition_variable gCv;
std::set<std::string> gPending;
std::atomic<bool> gStandalone{false};
Index gIndex;

std::int64_t nowMs() {
    return std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}

std::int64_t currentPid() {
#if defined(_WIN32)
    return static_cast<std::int64_t>(GetCurrentProcessId());
#else
    return static_cast<std::int64_t>(::getpid());
#endif
}

bool processAlive(std::int64_t pid) {
    if(pid <= 0) return false;
#if defined(_WIN32)
    HANDLE handle = OpenProcess(SYNCHRONIZE, FALSE, static_cast<DWORD>(pid));
    if(handle == nullptr) return GetLastError() == ERROR_ACCESS_DENIED;
    const auto wait = WaitForSingleObject(handle, 0);
    CloseHandle(handle);
    return wait == WAIT_TIMEOUT;
#else
    if(::kill(static_cast<pid_t>(pid), 0) == 0) return true;
    return errno == EPERM;
#endif
}

struct IndexFileLock {
    explicit IndexFileLock(const std::filesystem::path& dir) {
        std::filesystem::create_directories(dir);
        const auto lockPath = dir / ".index.lock";
#if defined(_WIN32)
        handle = CreateFileW(
            lockPath.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        if(handle == INVALID_HANDLE_VALUE) throw std::runtime_error("Replay cache lock failed");
        OVERLAPPED overlapped{};
        if(!LockFileEx(static_cast<HANDLE>(handle), LOCKFILE_EXCLUSIVE_LOCK, 0, 1, 0, &overlapped)) {
            CloseHandle(static_cast<HANDLE>(handle));
            handle = nullptr;
            throw std::runtime_error("Replay cache lock failed");
        }
#else
        fd = ::open(lockPath.c_str(), O_CREAT | O_RDWR, 0644);
        if(fd < 0 || ::flock(fd, LOCK_EX) != 0) {
            if(fd >= 0) ::close(fd);
            fd = -1;
            throw std::runtime_error("Replay cache lock failed");
        }
#endif
    }
    ~IndexFileLock() {
#if defined(_WIN32)
        if(handle != nullptr) {
            OVERLAPPED overlapped{};
            UnlockFileEx(static_cast<HANDLE>(handle), 0, 1, 0, &overlapped);
            CloseHandle(static_cast<HANDLE>(handle));
        }
#else
        if(fd >= 0) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
        }
#endif
    }
    IndexFileLock(const IndexFileLock&) = delete;
    IndexFileLock& operator=(const IndexFileLock&) = delete;

   private:
#if defined(_WIN32)
    void* handle = nullptr;
#else
    int fd = -1;
#endif
};

bool claimOwnerPid(const std::filesystem::path& directory) {
    std::filesystem::create_directories(directory);
    const auto stamp = directory / ".owner.pid";
    const auto text = std::to_string(currentPid());
    for(int attempt = 0; attempt < 3; attempt++) {
#if defined(_WIN32)
        HANDLE created = CreateFileW(stamp.c_str(), GENERIC_WRITE, FILE_SHARE_READ, nullptr, CREATE_NEW, FILE_ATTRIBUTE_NORMAL, nullptr);
        if(created != INVALID_HANDLE_VALUE) {
            DWORD written = 0;
            const auto ok = WriteFile(created, text.data(), static_cast<DWORD>(text.size()), &written, nullptr);
            CloseHandle(created);
            if(!ok || written != text.size()) {
                DeleteFileW(stamp.c_str());
                throw std::runtime_error("Replay cache owner stamp failed");
            }
            return true;
        }
        if(GetLastError() != ERROR_FILE_EXISTS) throw std::runtime_error("Replay cache owner stamp failed");
        HANDLE handle = CreateFileW(
            stamp.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if(handle == INVALID_HANDLE_VALUE) continue;
        OVERLAPPED overlapped{};
        if(!LockFileEx(handle, LOCKFILE_EXCLUSIVE_LOCK, 0, 1, 0, &overlapped)) {
            CloseHandle(handle);
            throw std::runtime_error("Replay cache owner stamp failed");
        }
        char bytes[64] = {};
        DWORD got = 0;
        if(!ReadFile(handle, bytes, sizeof(bytes) - 1, &got, nullptr)) {
            UnlockFileEx(handle, 0, 1, 0, &overlapped);
            CloseHandle(handle);
            throw std::runtime_error("Replay cache owner stamp failed");
        }
        const auto owner = std::strtoll(bytes, nullptr, 10);
        bool claimed = false;
        if(owner == currentPid() || owner == 0 || !processAlive(owner)) {
            SetFilePointer(handle, 0, nullptr, FILE_BEGIN);
            SetEndOfFile(handle);
            DWORD written = 0;
            const auto ok = WriteFile(handle, text.data(), static_cast<DWORD>(text.size()), &written, nullptr);
            claimed = ok && written == text.size();
            if(!claimed) {
                UnlockFileEx(handle, 0, 1, 0, &overlapped);
                CloseHandle(handle);
                throw std::runtime_error("Replay cache owner stamp failed");
            }
        }
        UnlockFileEx(handle, 0, 1, 0, &overlapped);
        CloseHandle(handle);
        if(owner == currentPid() || claimed) return true;
        return false;
#else
        int created = ::open(stamp.c_str(), O_CREAT | O_EXCL | O_WRONLY, 0644);
        if(created >= 0) {
            const auto wrote = ::write(created, text.data(), text.size());
            ::close(created);
            if(wrote != static_cast<ssize_t>(text.size())) {
                ::unlink(stamp.c_str());
                throw std::runtime_error("Replay cache owner stamp failed");
            }
            return true;
        }
        if(errno != EEXIST) throw std::runtime_error("Replay cache owner stamp failed");
        int fd = ::open(stamp.c_str(), O_RDWR);
        if(fd < 0) continue;
        if(::flock(fd, LOCK_EX) != 0) {
            ::close(fd);
            throw std::runtime_error("Replay cache owner stamp failed");
        }
        char bytes[64] = {};
        const auto got = ::read(fd, bytes, sizeof(bytes) - 1);
        if(got < 0) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
            throw std::runtime_error("Replay cache owner stamp failed");
        }
        const auto owner = got > 0 ? std::strtoll(bytes, nullptr, 10) : 0;
        if(owner == currentPid()) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
            return true;
        }
        if(owner != 0 && processAlive(owner)) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
            return false;
        }
        if(::lseek(fd, 0, SEEK_SET) < 0 || ::ftruncate(fd, 0) != 0 || ::write(fd, text.data(), text.size()) != static_cast<ssize_t>(text.size())) {
            ::flock(fd, LOCK_UN);
            ::close(fd);
            throw std::runtime_error("Replay cache owner stamp failed");
        }
        ::flock(fd, LOCK_UN);
        ::close(fd);
        return true;
#endif
    }
    return false;
}

std::int64_t readOwnerPid(const std::filesystem::path& directory) {
    std::ifstream in(directory / ".owner.pid");
    std::int64_t pid = 0;
    if(in) in >> pid;
    return pid;
}

std::filesystem::path indexPath(const std::filesystem::path& dir) {
    return dir / "index.json";
}

nlohmann::json entryJson(const Entry& entry) {
    nlohmann::json holds = nlohmann::json::array();
    for(const auto& hold : entry.holds) {
        holds.push_back(nlohmann::json{{"node", hold.nodeId}, {"token", hold.token}, {"pid", hold.pid}});
    }
    return nlohmann::json{{"key", entry.key},
                          {"kind", static_cast<int>(entry.kind)},
                          {"sourceHash", entry.sourceHash},
                          {"sizeBytes", entry.sizeBytes},
                          {"lastUseMs", entry.lastUseMs},
                          {"persistent", entry.persistent},
                          {"createdToken", entry.createdToken},
                          {"ownsFiles", entry.ownsFiles},
                          {"relativePath", entry.relativePath},
                          {"externalPath", entry.externalPath},
                          {"ownerPid", entry.ownerPid},
                          {"holds", std::move(holds)}};
}

Entry entryFromJson(const nlohmann::json& json) {
    Entry entry;
    entry.key = json.value("key", "");
    entry.kind = static_cast<ReplayCacheKind>(json.value("kind", 0));
    entry.sourceHash = json.value("sourceHash", "");
    entry.sizeBytes = json.value("sizeBytes", 0ull);
    entry.lastUseMs = json.value("lastUseMs", 0ll);
    entry.persistent = json.value("persistent", false);
    entry.createdToken = json.value("createdToken", 0ull);
    entry.ownsFiles = json.value("ownsFiles", false);
    entry.relativePath = json.value("relativePath", "");
    entry.externalPath = json.value("externalPath", "");
    entry.ownerPid = json.value("ownerPid", static_cast<std::int64_t>(0));
    if(json.contains("holds")) {
        for(const auto& hold : json["holds"]) {
            entry.holds.push_back(Hold{hold.value("node", 0ull), hold.value("token", 0ull), hold.value("pid", static_cast<std::int64_t>(0))});
        }
    }
    return entry;
}

void saveIndex(const std::filesystem::path& dir) {
    nlohmann::json entries = nlohmann::json::array();
    for(const auto& entry : gIndex.entries) entries.push_back(entryJson(entry));
    nlohmann::json root{{"limitBytes", gIndex.limitBytes}, {"entries", std::move(entries)}};
    std::filesystem::create_directories(dir);
    const auto path = indexPath(dir);
    const auto temporary = path.string() + ".tmp";
    {
        std::ofstream out;
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.open(temporary, std::ios::trunc);
        out << root.dump(2);
        out.close();
    }
    std::filesystem::rename(temporary, path);
}

void loadIndex(const std::filesystem::path& dir) {
    gIndex = Index{};
    const auto path = indexPath(dir);
    if(!std::filesystem::exists(path)) return;
    std::ifstream in(path);
    if(!in) return;
    nlohmann::json root;
    try {
        in >> root;
    } catch(const std::exception&) {
        return;
    }
    gIndex.limitBytes = root.value("limitBytes", kDefaultCacheLimit);
    if(root.contains("entries")) {
        for(const auto& item : root["entries"]) gIndex.entries.push_back(entryFromJson(item));
    }
}

Entry* findEntry(const std::string& key) {
    for(auto& entry : gIndex.entries) {
        if(entry.key == key) return &entry;
    }
    return nullptr;
}

std::uint64_t usedBytes() {
    std::uint64_t total = 0;
    for(const auto& entry : gIndex.entries) total += entry.sizeBytes;
    return total;
}

void removeUnitFiles(const std::filesystem::path& dir, const std::string& hash) {
    for(const auto& entry : gIndex.entries) {
        if(entry.sourceHash != hash || !entry.ownsFiles || entry.relativePath.empty()) continue;
        std::error_code error;
        std::filesystem::remove_all(dir / entry.relativePath, error);
    }
}

void eraseUnit(const std::string& hash) {
    gIndex.entries.erase(std::remove_if(gIndex.entries.begin(), gIndex.entries.end(), [&](const Entry& entry) { return entry.sourceHash == hash; }),
                         gIndex.entries.end());
}

std::uint64_t freeBytes(const std::filesystem::path& dir) {
    std::error_code error;
    const auto space = std::filesystem::space(dir, error);
    if(error) return 0;
    return static_cast<std::uint64_t>(space.available);
}

void throwFit(std::uint64_t needed, std::uint64_t limit, std::uint64_t freeSpace) {
    throw std::runtime_error("Replay cache needs " + std::to_string(needed) + " bytes, limit " + std::to_string(limit) + " bytes, free "
                             + std::to_string(freeSpace) + " bytes");
}

void ensureSpace(const std::filesystem::path& dir, const CacheSlotRequest& request) {
    if(findEntry(request.key) != nullptr) return;
    if(request.sizeBytes == 0 && request.diskBytes == 0) return;
    const auto limit = gIndex.limitBytes;
    if(request.sizeBytes > limit) throwFit(request.sizeBytes, limit, freeBytes(dir));
    auto fits = [&]() { return usedBytes() + request.sizeBytes <= limit && request.diskBytes <= freeBytes(dir); };
    while(!fits()) {
        std::map<std::string, std::tuple<std::uint64_t, std::int64_t, bool>> groups;
        for(const auto& entry : gIndex.entries) {
            const auto found = groups.find(entry.sourceHash);
            if(found == groups.end()) {
                groups.emplace(entry.sourceHash, std::make_tuple(entry.sizeBytes, entry.lastUseMs, !entry.holds.empty()));
                continue;
            }
            std::get<0>(found->second) += entry.sizeBytes;
            std::get<1>(found->second) = std::max(std::get<1>(found->second), entry.lastUseMs);
            if(!entry.holds.empty()) std::get<2>(found->second) = true;
        }
        std::vector<std::string> victims;
        for(const auto& group : groups) {
            if(std::get<2>(group.second) || group.first == request.sourceHash) continue;
            victims.push_back(group.first);
        }
        if(victims.empty()) {
            saveIndex(dir);
            throwFit(std::max(request.sizeBytes, request.diskBytes), limit, freeBytes(dir));
        }
        std::sort(victims.begin(), victims.end(), [&](const std::string& a, const std::string& b) {
            const auto& left = groups[a];
            const auto& right = groups[b];
            if(std::get<1>(left) != std::get<1>(right)) return std::get<1>(left) < std::get<1>(right);
            return std::get<0>(left) > std::get<0>(right);
        });
        removeUnitFiles(dir, victims.front());
        eraseUnit(victims.front());
        saveIndex(dir);
    }
}

void addHold(Entry& entry, std::uint64_t nodeId, std::uint64_t token, bool persistent) {
    const auto same = std::find_if(entry.holds.begin(), entry.holds.end(), [&](const Hold& hold) {
        return hold.nodeId == nodeId && hold.token == token;
    });
    if(same == entry.holds.end()) entry.holds.push_back(Hold{nodeId, token, currentPid()});
    entry.lastUseMs = nowMs();
    if(persistent) entry.persistent = true;
}

void dropHolds(const std::filesystem::path& dir, const std::function<bool(const Hold&)>& match) {
    const auto pid = currentPid();
    gIndex.entries.erase(
        std::remove_if(gIndex.entries.begin(),
                       gIndex.entries.end(),
                       [&](Entry& entry) {
                           const auto before = entry.holds.size();
                           entry.holds.erase(
                               std::remove_if(entry.holds.begin(), entry.holds.end(), [&](const Hold& hold) { return hold.pid == pid && match(hold); }),
                               entry.holds.end());
                           if(before == entry.holds.size() || !entry.holds.empty() || entry.persistent || entry.createdToken == 0) return false;
                           if(entry.ownerPid != pid) return false;
                           if(entry.ownsFiles && !entry.relativePath.empty()) {
                               std::error_code error;
                               std::filesystem::remove_all(dir / entry.relativePath, error);
                           }
                           return true;
                       }),
        gIndex.entries.end());
}

}  // namespace

void setReplayCacheStandalone(bool standalone) {
    gStandalone.store(standalone);
}

std::filesystem::path hostCacheDirectory(bool standalone) {
    const auto overrideDir = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_CACHE", "", false);
    if(!overrideDir.empty()) return overrideDir;
    if(standalone || gStandalone.load()) return std::filesystem::path("/data/depthai/replay_cache");
    return platform::getDaiCacheDir() / "replay-cache";
}

std::string sha1OfBytes(const std::uint8_t* data, std::size_t size) {
    SHA1 hash;
    hash.update(data, size);
    return hash.final();
}

std::string sha1OfFile(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if(!in) throw std::runtime_error("ReplayVideo source cannot be read: " + path.string());
    SHA1 hash;
    hash.update(in);
    return hash.final();
}

std::string sha1OfDirectory(const std::filesystem::path& directory) {
    std::vector<std::filesystem::path> files;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.') continue;
        files.push_back(entry.path());
    }
    std::sort(files.begin(), files.end(), [](const std::filesystem::path& a, const std::filesystem::path& b) {
        return a.filename().string() < b.filename().string();
    });
    SHA1 hash;
    const char zero = 0;
    for(const auto& file : files) {
        const auto name = file.filename().string();
        hash.update(name);
        hash.update(&zero, 1);
        std::ifstream in(file, std::ios::binary);
        if(!in) throw std::runtime_error("ReplayVideo source cannot be read: " + file.string());
        hash.update(in);
    }
    return hash.final();
}

std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata) {
    SHA1 hash;
    const char zero = 0;
    const auto fileName = file.filename().string();
    hash.update(fileName);
    hash.update(&zero, 1);
    {
        std::ifstream in(file, std::ios::binary);
        if(!in) throw std::runtime_error("ReplayVideo source cannot be read: " + file.string());
        hash.update(in);
    }
    const auto metaName = metadata.filename().string();
    hash.update(metaName);
    hash.update(&zero, 1);
    std::ifstream in(metadata, std::ios::binary);
    if(!in) throw std::runtime_error("ReplayVideo metadata file is missing: " + metadata.string());
    hash.update(in);
    return hash.final();
}

CacheSlot beginCacheEntry(std::uint64_t nodeId, std::uint64_t pipelineToken, bool persistent, const CacheSlotRequest& request) {
    const auto dir = hostCacheDirectory(false);
    for(;;) {
        std::unique_lock<std::mutex> lock(gMutex);
        gCv.wait(lock, [&]() { return gPending.count(request.key) == 0; });
        bool blocked = false;
        {
            IndexFileLock fileLock(dir);
            loadIndex(dir);
            CacheSlot slot;
            if(auto* existing = findEntry(request.key)) {
                const auto previous = *existing;
                try {
                    addHold(*existing, nodeId, pipelineToken, persistent);
                    saveIndex(dir);
                } catch(...) {
                    *existing = previous;
                    throw;
                }
                slot.hit = true;
                if(existing->ownsFiles && !existing->relativePath.empty())
                    slot.path = dir / existing->relativePath;
                else
                    slot.path = existing->externalPath;
                slot.logs.push_back("Replay cache hit " + existing->sourceHash);
                return slot;
            }
            ensureSpace(dir, request);
            gPending.insert(request.key);
            try {
                saveIndex(dir);
                slot.hit = false;
                if(request.ownsFiles) {
                    slot.path = dir / sanitizeReplayCacheKey(request.key);
                    if(!claimOwnerPid(slot.path)) {
                        blocked = true;
                        gPending.erase(request.key);
                        gCv.notify_all();
                    }
                } else {
                    slot.path = request.externalPath;
                }
            } catch(...) {
                gPending.erase(request.key);
                gCv.notify_all();
                throw;
            }
            if(!blocked) return slot;
        }
        lock.unlock();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void commitCacheEntry(std::uint64_t nodeId, std::uint64_t pipelineToken, bool persistent, const CacheSlotRequest& request) {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    std::optional<Entry> previous;
    if(auto* existing = findEntry(request.key)) {
        previous = *existing;
        addHold(*existing, nodeId, pipelineToken, persistent);
    } else {
        Entry entry;
        entry.key = request.key;
        entry.kind = request.kind;
        entry.sourceHash = request.sourceHash;
        entry.sizeBytes = request.sizeBytes;
        entry.lastUseMs = nowMs();
        entry.persistent = persistent;
        entry.createdToken = pipelineToken;
        entry.ownsFiles = request.ownsFiles;
        entry.relativePath = request.ownsFiles ? sanitizeReplayCacheKey(request.key) : "";
        entry.externalPath = request.ownsFiles ? "" : request.externalPath.string();
        entry.ownerPid = currentPid();
        entry.holds.push_back(Hold{nodeId, pipelineToken, entry.ownerPid});
        gIndex.entries.push_back(std::move(entry));
    }
    try {
        saveIndex(dir);
    } catch(...) {
        if(previous)
            *findEntry(request.key) = std::move(*previous);
        else
            gIndex.entries.erase(std::remove_if(gIndex.entries.begin(), gIndex.entries.end(), [&](const Entry& entry) { return entry.key == request.key; }),
                                 gIndex.entries.end());
        // The caller still owns the failed reservation. abortCacheEntry removes
        // its files before releasing the key to a waiting writer.
        throw;
    }
    gPending.erase(request.key);
    gCv.notify_all();
}

void abortCacheEntry(const std::string& key) {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    gPending.erase(key);
    const auto folder = dir / sanitizeReplayCacheKey(key);
    const auto stamped = readOwnerPid(folder);
    if(stamped == currentPid()) {
        std::error_code error;
        std::filesystem::remove_all(folder, error);
        if(const auto* entry = findEntry(key); entry != nullptr && entry->ownerPid == currentPid()) {
            gIndex.entries.erase(std::remove_if(gIndex.entries.begin(), gIndex.entries.end(), [&](const Entry& item) { return item.key == key; }),
                                 gIndex.entries.end());
            saveIndex(dir);
        }
    }
    gCv.notify_all();
}

void releaseReplayNode(std::uint64_t nodeId, std::uint64_t pipelineToken) {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    if(!std::filesystem::exists(dir)) return;
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    dropHolds(dir, [&](const Hold& hold) { return hold.nodeId == nodeId && hold.token == pipelineToken; });
    saveIndex(dir);
}

ReplayCacheInfo readHostCacheInfo() {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    ReplayCacheInfo info;
    info.limitBytes = gIndex.limitBytes;
    for(const auto& entry : gIndex.entries) {
        ReplayCacheEntry row;
        row.key = entry.key;
        row.kind = entry.kind;
        row.sourceHash = entry.sourceHash;
        row.sizeBytes = entry.sizeBytes;
        row.lastUseMs = entry.lastUseMs;
        row.inUse = !entry.holds.empty();
        info.usedBytes += entry.sizeBytes;
        info.entries.push_back(std::move(row));
    }
    return info;
}

void writeHostCacheLimit(std::uint64_t bytes) {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    gIndex.limitBytes = bytes;
    saveIndex(dir);
}

void clearHostCache() {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    if(!std::filesystem::exists(dir)) return;
    IndexFileLock fileLock(dir);
    loadIndex(dir);
    for(auto& entry : gIndex.entries) {
        entry.holds.erase(std::remove_if(entry.holds.begin(), entry.holds.end(), [](const Hold& hold) { return !processAlive(hold.pid); }), entry.holds.end());
    }
    std::vector<std::string> hashes;
    for(const auto& entry : gIndex.entries) {
        if(entry.holds.empty()) hashes.push_back(entry.sourceHash);
    }
    std::sort(hashes.begin(), hashes.end());
    hashes.erase(std::unique(hashes.begin(), hashes.end()), hashes.end());
    for(const auto& hash : hashes) {
        bool busy = false;
        for(const auto& entry : gIndex.entries) {
            if(entry.sourceHash == hash && !entry.holds.empty()) busy = true;
        }
        if(busy) continue;
        removeUnitFiles(dir, hash);
        eraseUnit(hash);
    }
    saveIndex(dir);
}

}  // namespace replay
}  // namespace dai
