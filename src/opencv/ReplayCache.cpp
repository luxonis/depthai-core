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
#include "utility/DevicePaths.hpp"
#include "utility/Environment.hpp"
#include "utility/Platform.hpp"
#include "utility/ReplayCacheIndex.hpp"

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

using Entry = CacheEntry;
using Hold = CacheHold;

std::mutex gMutex;
std::condition_variable gCv;
std::set<std::string> gPending;
std::atomic<bool> gStandalone{false};
CacheIndex gIndex;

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

void saveIndex(const std::filesystem::path& dir) {
    gIndex.save(dir);
}

void loadIndex(const std::filesystem::path& dir) {
    gIndex = CacheIndex::load(dir, kDefaultCacheLimit);
}

Entry* findEntry(const std::string& key) {
    return gIndex.find(key);
}

void ensureSpace(const std::filesystem::path& dir, const CacheSlotRequest& request) {
    if(findEntry(request.key) != nullptr) return;
    if(request.sizeBytes == 0 && request.diskBytes == 0) return;
    const auto limit = gIndex.limitBytes;
    if(request.sizeBytes > limit) throwCacheFit(request.sizeBytes, limit, freeBytes(dir));
    while(gIndex.usedBytes() + request.sizeBytes > limit || request.diskBytes > freeBytes(dir)) {
        const auto victim = gIndex.victim(request.sourceHash);
        if(!victim) {
            saveIndex(dir);
            throwCacheFit(std::max(request.sizeBytes, request.diskBytes), limit, freeBytes(dir));
        }
        gIndex.eraseUnit(dir, *victim);
        saveIndex(dir);
    }
}

void addHold(Entry& entry, std::uint64_t nodeId, std::uint64_t token, bool persistent) {
    const auto same = std::find_if(entry.holds.begin(), entry.holds.end(), [&](const Hold& hold) { return hold.nodeId == nodeId && hold.token == token; });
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
    if(standalone || gStandalone.load()) return std::filesystem::path(devicepaths::kReplayCache);
    return platform::getDaiCacheDir() / "replay-cache";
}

CacheSlot beginCacheEntry(std::uint64_t nodeId, std::uint64_t pipelineToken, bool persistent, const CacheSlotRequest& request) {
    const auto dir = hostCacheDirectory(false);
    for(;;) {
        std::unique_lock<std::mutex> lock(gMutex);
        gCv.wait(lock, [&]() { return gPending.count(request.key) == 0; });
        bool blocked = false;
        {
            CacheIndexLock fileLock(dir);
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
    CacheIndexLock fileLock(dir);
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
        throw;
    }
    gPending.erase(request.key);
    gCv.notify_all();
}

void abortCacheEntry(const std::string& key) {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    CacheIndexLock fileLock(dir);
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
    CacheIndexLock fileLock(dir);
    loadIndex(dir);
    dropHolds(dir, [&](const Hold& hold) { return hold.nodeId == nodeId && hold.token == pipelineToken; });
    saveIndex(dir);
}

ReplayCacheInfo readHostCacheInfo() {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    CacheIndexLock fileLock(dir);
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
    CacheIndexLock fileLock(dir);
    loadIndex(dir);
    gIndex.limitBytes = bytes;
    saveIndex(dir);
}

void clearHostCache() {
    const auto dir = hostCacheDirectory(false);
    std::lock_guard<std::mutex> lock(gMutex);
    if(!std::filesystem::exists(dir)) return;
    CacheIndexLock fileLock(dir);
    loadIndex(dir);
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
        gIndex.eraseUnit(dir, hash);
    }
    saveIndex(dir);
}

}  // namespace replay
}  // namespace dai
