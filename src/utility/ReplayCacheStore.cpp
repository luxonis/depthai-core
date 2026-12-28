#include "utility/ReplayCacheStore.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <limits>
#include <mutex>
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>

#include "utility/DevicePaths.hpp"
#include "utility/Environment.hpp"
#include "utility/Platform.hpp"
#include "utility/ReplayArchive.hpp"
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

std::filesystem::path cacheEntryPath(const std::string& key);
std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files);

constexpr const char* kStagingSuffix = ".partial";
constexpr const char* kScratchPrefix = "unpack_";

struct CacheHold {
    std::uint64_t nodeId = 0;
    std::uint64_t token = 0;
    std::int64_t pid = 0;
};

struct CacheEntry {
    std::string key;
    ReplayCacheKind kind = ReplayCacheKind::SOURCE;
    std::string sourceHash;
    std::uint64_t sizeBytes = 0;
    std::int64_t lastUseMs = 0;
    bool persistent = false;
    bool removeWhenIdle = false;
    bool ownsFiles = false;
    std::string relativePath;
    std::string externalPath;
    std::int64_t ownerPid = 0;
    std::vector<CacheHold> holds;

    std::string unit() const {
        return sourceHash.empty() ? key : sourceHash;
    }
};

struct CacheIndex {
    std::uint64_t limitBytes = kDefaultCacheLimit;
    std::vector<CacheEntry> entries;
};

struct Holder {
    std::uint64_t nodeId = kRpcHolder;
    std::uint64_t token = 0;
};

struct Upload {
    std::uint64_t total = 0;
    bool directory = false;
    std::map<std::string, std::uint64_t> files;
    std::map<std::string, std::uint64_t> written;
    std::uint64_t writtenBytes = 0;
    int loggedBucket = 0;
};

std::mutex gMutex;
std::condition_variable gCv;
std::map<std::string, std::uint64_t> gReserved;
std::map<std::string, int> gScratchLeases;
std::map<std::string, Upload> gUploads;
std::atomic<int> gDeviceMode{0};
CacheIndex gIndex;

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

bool firmware() {
    return gDeviceMode.load() == 2;
}

std::uint64_t add(std::uint64_t a, std::uint64_t b) {
    return b > std::numeric_limits<std::uint64_t>::max() - a ? std::numeric_limits<std::uint64_t>::max() : a + b;
}

std::uint64_t freeBytes(const std::filesystem::path& dir) {
    std::error_code error;
    const auto space = std::filesystem::space(dir, error);
    return error ? 0 : static_cast<std::uint64_t>(space.available);
}

[[noreturn]] void throwCacheFit(const std::filesystem::path& dir, std::uint64_t needed) {
    throw std::runtime_error("Replay cache needs " + std::to_string(needed) + " bytes, limit " + std::to_string(gIndex.limitBytes) + " bytes, free "
                             + std::to_string(freeBytes(dir)) + " bytes");
}

std::uint64_t treeBytes(const std::filesystem::path& path) {
    std::error_code error;
    if(std::filesystem::is_regular_file(path, error)) {
        const auto size = std::filesystem::file_size(path, error);
        return error ? 0 : static_cast<std::uint64_t>(size);
    }
    if(!std::filesystem::is_directory(path, error)) return 0;
    std::uint64_t sum = 0;
    std::filesystem::recursive_directory_iterator cursor(path, std::filesystem::directory_options::skip_permission_denied, error);
    for(const std::filesystem::recursive_directory_iterator end; !error && cursor != end; cursor.increment(error)) {
        std::error_code fileError;
        if(!cursor->is_regular_file(fileError)) continue;
        const auto size = cursor->file_size(fileError);
        if(!fileError) sum = add(sum, static_cast<std::uint64_t>(size));
    }
    return sum;
}

std::string stagingName(const std::string& key) {
    return sanitizeReplayCacheKey(key) + "." + std::to_string(currentPid()) + kStagingSuffix;
}

std::int64_t stagingPid(const std::string& name) {
    const std::string suffix = kStagingSuffix;
    if(name.size() <= suffix.size() || name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) return -1;
    const auto stem = name.substr(0, name.size() - suffix.size());
    const auto dot = stem.rfind('.');
    if(dot == std::string::npos || stem.size() - dot - 1 == 0 || stem.size() - dot - 1 > 18
       || stem.find_first_not_of("0123456789", dot + 1) != std::string::npos)
        return 0;
    return std::stoll(stem.substr(dot + 1));
}

bool isScratchName(const std::string& name) {
    return name.rfind(kScratchPrefix, 0) == 0 && name.size() > std::char_traits<char>::length(kScratchPrefix);
}

std::filesystem::path pathOf(const std::filesystem::path& dir, const CacheEntry& entry) {
    return entry.ownsFiles ? dir / entry.relativePath : std::filesystem::path(entry.externalPath);
}

CacheEntry* findEntry(const std::string& key) {
    for(auto& entry : gIndex.entries) {
        if(entry.key == key) return &entry;
    }
    return nullptr;
}

void removeFiles(const std::filesystem::path& dir, const CacheEntry& entry) {
    if(!entry.ownsFiles || entry.relativePath.empty()) return;
    std::error_code error;
    std::filesystem::remove_all(dir / entry.relativePath, error);
}

void loadIndex(const std::filesystem::path& dir) {
    gIndex = CacheIndex{};
    std::ifstream in(dir / "index.json");
    nlohmann::json root;
    if(in) {
        try {
            in >> root;
        } catch(const std::exception&) {
            root = nlohmann::json{};
        }
    }
    if(root.is_object()) {
        gIndex.limitBytes = root.value("limitBytes", kDefaultCacheLimit);
        for(const auto& item : root.value("entries", nlohmann::json::array())) {
            CacheEntry entry;
            entry.key = item.value("key", "");
            entry.kind = static_cast<ReplayCacheKind>(item.value("kind", 0));
            entry.sourceHash = item.value("sourceHash", "");
            entry.sizeBytes = item.value("sizeBytes", 0ull);
            entry.lastUseMs = item.value("lastUseMs", 0ll);
            entry.persistent = item.value("persistent", false);
            entry.removeWhenIdle = item.value("removeWhenIdle", false);
            entry.ownsFiles = item.value("ownsFiles", false);
            entry.relativePath = item.value("relativePath", "");
            entry.externalPath = item.value("externalPath", "");
            entry.ownerPid = item.value("ownerPid", static_cast<std::int64_t>(0));
            for(const auto& hold : item.value("holds", nlohmann::json::array())) {
                const CacheHold parsed{hold.value("node", 0ull), hold.value("token", 0ull), hold.value("pid", static_cast<std::int64_t>(0))};
                if(processAlive(parsed.pid)) entry.holds.push_back(parsed);
            }
            if(entry.key.empty() || (entry.ownsFiles && (entry.relativePath.empty() || !std::filesystem::exists(dir / entry.relativePath)))) continue;
            if(!entry.ownsFiles && entry.externalPath.empty()) continue;
            gIndex.entries.push_back(std::move(entry));
        }
    }
    std::error_code error;
    std::filesystem::directory_iterator cursor(dir, error);
    for(const std::filesystem::directory_iterator end; !error && cursor != end; cursor.increment(error)) {
        const auto pid = stagingPid(cursor->path().filename().string());
        if(pid < 0 || pid == currentPid() || processAlive(pid)) continue;
        std::error_code removeError;
        std::filesystem::remove_all(cursor->path(), removeError);
    }
}

void saveIndex(const std::filesystem::path& dir) {
    nlohmann::json rows = nlohmann::json::array();
    for(const auto& entry : gIndex.entries) {
        nlohmann::json holds = nlohmann::json::array();
        for(const auto& hold : entry.holds) holds.push_back(nlohmann::json{{"node", hold.nodeId}, {"token", hold.token}, {"pid", hold.pid}});
        rows.push_back(nlohmann::json{{"key", entry.key},
                                      {"kind", static_cast<int>(entry.kind)},
                                      {"sourceHash", entry.sourceHash},
                                      {"sizeBytes", entry.sizeBytes},
                                      {"lastUseMs", entry.lastUseMs},
                                      {"persistent", entry.persistent},
                                      {"removeWhenIdle", entry.removeWhenIdle},
                                      {"ownsFiles", entry.ownsFiles},
                                      {"relativePath", entry.relativePath},
                                      {"externalPath", entry.externalPath},
                                      {"ownerPid", entry.ownerPid},
                                      {"holds", std::move(holds)}});
    }
    const nlohmann::json root{{"limitBytes", gIndex.limitBytes}, {"entries", std::move(rows)}};
    std::filesystem::create_directories(dir);
    const auto path = dir / "index.json";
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

template <typename Change>
void saveOrRestore(const std::filesystem::path& dir, Change&& change) {
    const auto previous = gIndex;
    try {
        change();
        saveIndex(dir);
    } catch(...) {
        gIndex = previous;
        throw;
    }
}

class IndexFileLock {
   public:
    explicit IndexFileLock(const std::filesystem::path& dir) {
        std::filesystem::create_directories(dir);
        const auto lockPath = dir / ".index.lock";
#if defined(_WIN32)
        handle = CreateFileW(
            lockPath.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
        OVERLAPPED overlapped{};
        if(handle == INVALID_HANDLE_VALUE || !LockFileEx(handle, LOCKFILE_EXCLUSIVE_LOCK, 0, 1, 0, &overlapped)) {
            if(handle != INVALID_HANDLE_VALUE) CloseHandle(handle);
            throw std::runtime_error("Replay cache lock failed");
        }
#else
        fd = ::open(lockPath.c_str(), O_CREAT | O_RDWR, 0644);
        if(fd < 0 || ::flock(fd, LOCK_EX) != 0) {
            if(fd >= 0) ::close(fd);
            throw std::runtime_error("Replay cache lock failed");
        }
#endif
    }
    ~IndexFileLock() {
#if defined(_WIN32)
        OVERLAPPED overlapped{};
        UnlockFileEx(handle, 0, 1, 0, &overlapped);
        CloseHandle(handle);
#else
        ::flock(fd, LOCK_UN);
        ::close(fd);
#endif
    }
    IndexFileLock(const IndexFileLock&) = delete;
    IndexFileLock& operator=(const IndexFileLock&) = delete;

   private:
#if defined(_WIN32)
    HANDLE handle = INVALID_HANDLE_VALUE;
#else
    int fd = -1;
#endif
};

struct Scope {
    std::filesystem::path dir = replayCacheDirectory();
    IndexFileLock fileLock{dir};
    Scope() {
        loadIndex(dir);
    }
};

bool scratchHeld(const std::string& name) {
    const auto lease = gScratchLeases.find(name);
    if(lease != gScratchLeases.end() && lease->second > 0) return true;
    const auto hash = name.substr(std::char_traits<char>::length(kScratchPrefix));
    for(const auto& entry : gIndex.entries) {
        if(!entry.holds.empty() && (entry.key == hash || entry.sourceHash == hash)) return true;
    }
    return false;
}

struct Usage {
    std::uint64_t used = 0;
    std::uint64_t busy = 0;
    std::uint64_t unwritten = 0;
};

Usage usageOf(const std::filesystem::path& dir) {
    Usage usage;
    for(const auto& entry : gIndex.entries) {
        usage.used = add(usage.used, entry.sizeBytes);
        if(!entry.holds.empty()) usage.busy = add(usage.busy, entry.sizeBytes);
    }
    std::map<std::string, std::uint64_t> own;
    for(const auto& reserved : gReserved) own.emplace(stagingName(reserved.first), reserved.second);
    std::error_code error;
    std::filesystem::directory_iterator cursor(dir, error);
    for(const std::filesystem::directory_iterator end; !error && cursor != end; cursor.increment(error)) {
        const auto name = cursor->path().filename().string();
        const bool staging = stagingPid(name) >= 0;
        std::error_code typeError;
        if(!staging && !(isScratchName(name) && cursor->is_directory(typeError))) continue;
        const auto onDisk = treeBytes(cursor->path());
        auto counted = onDisk;
        if(const auto mine = own.find(name); mine != own.end()) {
            counted = std::max(mine->second, onDisk);
            usage.unwritten = add(usage.unwritten, counted - onDisk);
        }
        usage.used = add(usage.used, counted);
        if(staging || !firmware() || scratchHeld(name)) usage.busy = add(usage.busy, counted);
    }
    return usage;
}

bool removeIdleScratch(const std::filesystem::path& dir) {
    if(!firmware()) return false;
    std::optional<std::filesystem::path> oldest;
    std::filesystem::file_time_type oldestTime{};
    std::error_code error;
    std::filesystem::directory_iterator cursor(dir, error);
    for(const std::filesystem::directory_iterator end; !error && cursor != end; cursor.increment(error)) {
        const auto name = cursor->path().filename().string();
        std::error_code entryError;
        if(!isScratchName(name) || !cursor->is_directory(entryError) || scratchHeld(name)) continue;
        const auto time = std::filesystem::last_write_time(cursor->path(), entryError);
        if(!oldest || time < oldestTime) {
            oldest = cursor->path();
            oldestTime = time;
        }
    }
    if(!oldest) return false;
    std::filesystem::remove_all(*oldest, error);
    if(std::filesystem::exists(*oldest)) throw std::runtime_error("Replay cache scratch cannot be removed: " + oldest->string());
    return true;
}

std::optional<std::string> victimUnit(const std::string& keep) {
    struct Unit {
        std::uint64_t size = 0;
        std::int64_t lastUse = 0;
        bool busy = false;
    };
    std::map<std::string, Unit> units;
    for(const auto& entry : gIndex.entries) {
        auto& unit = units[entry.unit()];
        unit.size = add(unit.size, entry.sizeBytes);
        unit.lastUse = std::max(unit.lastUse, entry.lastUseMs);
        unit.busy = unit.busy || !entry.holds.empty();
    }
    std::optional<std::string> chosen;
    const Unit* best = nullptr;
    for(const auto& item : units) {
        if(item.second.busy || (!keep.empty() && item.first == keep)) continue;
        if(best == nullptr || item.second.lastUse < best->lastUse || (item.second.lastUse == best->lastUse && item.second.size > best->size)) {
            best = &item.second;
            chosen = item.first;
        }
    }
    return chosen;
}

void eraseUnit(const std::filesystem::path& dir, const std::string& unit) {
    for(const auto& entry : gIndex.entries) {
        if(entry.unit() == unit) removeFiles(dir, entry);
    }
    auto& entries = gIndex.entries;
    entries.erase(std::remove_if(entries.begin(), entries.end(), [&](const CacheEntry& entry) { return entry.unit() == unit; }), entries.end());
}

void ensureSpace(const std::filesystem::path& dir, std::uint64_t needed, std::uint64_t diskNeeded, const std::string& keep) {
    if(needed == 0 && diskNeeded == 0) return;
    const auto limit = gIndex.limitBytes;
    auto usage = usageOf(dir);
    if(add(usage.busy, needed) > limit) throwCacheFit(dir, add(usage.busy, needed));
    while(add(usage.used, needed) > limit || add(usage.unwritten, diskNeeded) > freeBytes(dir)) {
        if(!removeIdleScratch(dir)) {
            const auto victim = victimUnit(keep);
            if(!victim) throwCacheFit(dir, std::max(needed, diskNeeded));
            eraseUnit(dir, *victim);
            saveIndex(dir);
        }
        usage = usageOf(dir);
    }
}

void addHold(CacheEntry& entry, const Holder& holder, std::optional<bool> persistent) {
    const bool counted = holder.nodeId == kRpcHolder;
    const auto pid = currentPid();
    const auto same = std::find_if(entry.holds.begin(), entry.holds.end(), [&](const CacheHold& hold) {
        return !counted && hold.nodeId == holder.nodeId && hold.token == holder.token && hold.pid == pid;
    });
    if(same == entry.holds.end()) entry.holds.push_back(CacheHold{holder.nodeId, holder.token, pid});
    entry.lastUseMs = nowMs();
    if(persistent && *persistent) entry.persistent = true;
    if(persistent && !*persistent) entry.removeWhenIdle = true;
}

void releaseHolds(const std::filesystem::path& dir, const std::vector<std::string>* keys, const Holder& holder) {
    const auto pid = currentPid();
    const auto matches = [&](const CacheHold& hold) { return hold.pid == pid && hold.nodeId == holder.nodeId && hold.token == holder.token; };
    const auto drop = [&](CacheEntry& entry, bool one) {
        const auto before = entry.holds.size();
        if(one) {
            const auto found = std::find_if(entry.holds.begin(), entry.holds.end(), matches);
            if(found != entry.holds.end()) entry.holds.erase(found);
        } else {
            entry.holds.erase(std::remove_if(entry.holds.begin(), entry.holds.end(), matches), entry.holds.end());
        }
        return before != entry.holds.size();
    };
    std::set<std::string> released;
    if(keys == nullptr) {
        for(auto& entry : gIndex.entries) {
            if(drop(entry, false)) released.insert(entry.key);
        }
    } else {
        for(const auto& key : *keys) {
            auto* entry = findEntry(key);
            if(entry != nullptr && drop(*entry, holder.nodeId == kRpcHolder)) released.insert(key);
        }
    }
    auto& entries = gIndex.entries;
    entries.erase(
        std::remove_if(entries.begin(),
                       entries.end(),
                       [&](const CacheEntry& entry) {
                           if(released.count(entry.key) == 0 || !entry.holds.empty() || !entry.removeWhenIdle || entry.persistent || entry.ownerPid != pid)
                               return false;
                           removeFiles(dir, entry);
                           return true;
                       }),
        entries.end());
}

void finishPending(const std::string& key) {
    gReserved.erase(key);
    gCv.notify_all();
}

CacheSlot beginEntry(const std::optional<Holder>& holder, std::optional<bool> persistent, const CacheSlotRequest& request, bool wait) {
    std::unique_lock<std::mutex> lock(gMutex);
    if(wait)
        gCv.wait(lock, [&] { return gReserved.count(request.key) == 0; });
    else if(gReserved.count(request.key) != 0)
        throw std::runtime_error("Replay cache upload already started");
    Scope scope;
    CacheSlot slot;
    if(auto* existing = findEntry(request.key)) {
        if(!holder) throw std::runtime_error("Replay cache upload already exists");
        saveOrRestore(scope.dir, [&] { addHold(*findEntry(request.key), *holder, persistent); });
        existing = findEntry(request.key);
        slot.hit = true;
        slot.path = pathOf(scope.dir, *existing);
        slot.logs.push_back("Replay cache hit " + existing->sourceHash);
        return slot;
    }
    ensureSpace(scope.dir, request.sizeBytes, request.ownsFiles ? request.sizeBytes : 0, request.sourceHash);
    slot.path = request.ownsFiles ? scope.dir / stagingName(request.key) : request.externalPath;
    if(request.ownsFiles) {
        std::filesystem::remove_all(slot.path);
        if(request.singleFile) {
            std::ofstream created(slot.path, std::ios::binary | std::ios::trunc);
            if(!created) throw std::runtime_error("Replay cache upload cannot be created");
        } else {
            std::filesystem::create_directories(slot.path);
        }
    }
    gReserved[request.key] = request.sizeBytes;
    return slot;
}

std::filesystem::path commitEntry(const Scope& scope, const std::optional<Holder>& holder, std::optional<bool> persistent, const CacheSlotRequest& request) {
    const auto staging = scope.dir / stagingName(request.key);
    if(findEntry(request.key) != nullptr) {
        if(holder) saveOrRestore(scope.dir, [&] { addHold(*findEntry(request.key), *holder, persistent); });
        std::error_code error;
        if(request.ownsFiles) std::filesystem::remove_all(staging, error);
        finishPending(request.key);
        return pathOf(scope.dir, *findEntry(request.key));
    }
    const auto reserved = gReserved.count(request.key) != 0 ? gReserved[request.key] : 0;
    if(request.sizeBytes > reserved) {
        const auto extra = request.sizeBytes - reserved;
        ensureSpace(scope.dir, extra, request.ownsFiles ? extra : 0, request.sourceHash);
    }
    CacheEntry entry;
    entry.key = request.key;
    entry.kind = request.kind;
    entry.sourceHash = request.sourceHash;
    entry.sizeBytes = request.sizeBytes;
    entry.lastUseMs = nowMs();
    entry.ownsFiles = request.ownsFiles;
    entry.relativePath = request.ownsFiles ? sanitizeReplayCacheKey(request.key) : "";
    entry.externalPath = request.ownsFiles ? "" : request.externalPath.string();
    entry.ownerPid = currentPid();
    if(holder) addHold(entry, *holder, persistent);
    const auto final = scope.dir / entry.relativePath;
    if(request.ownsFiles) {
        std::filesystem::remove_all(final);
        std::filesystem::rename(staging, final);
    }
    try {
        saveOrRestore(scope.dir, [&] { gIndex.entries.push_back(entry); });
    } catch(...) {
        std::error_code error;
        if(request.ownsFiles) std::filesystem::rename(final, staging, error);
        throw;
    }
    finishPending(request.key);
    return pathOf(scope.dir, entry);
}

void abortEntry(const std::string& key) {
    std::error_code error;
    std::filesystem::remove_all(replayCacheDirectory() / stagingName(key), error);
    finishPending(key);
}

void logUpload(const std::string& hash, Upload& upload, std::uint64_t done) {
    const int bucket = upload.total == 0 ? 100 : static_cast<int>(static_cast<long double>(done) * 100 / upload.total) / 10 * 10;
    while(upload.loggedBucket + 10 <= bucket) {
        upload.loggedBucket += 10;
        spdlog::warn("Replay upload {} {}/{} bytes", hash, upload.loggedBucket >= 100 ? upload.total : done, upload.total);
    }
}

bool validHash(const std::string& hash) {
    return hash.size() == 40 && hash.find_first_not_of("0123456789abcdef") == std::string::npos;
}

std::tuple<bool, std::string, std::uint64_t> prepareUpload(const std::string& hash, Upload upload) {
    CacheSlotRequest request;
    request.key = hash;
    request.sourceHash = hash;
    request.sizeBytes = upload.total;
    request.ownsFiles = true;
    request.singleFile = !upload.directory;
    const auto slot = beginEntry(Holder{}, std::nullopt, request, false);
    if(slot.hit) {
        std::error_code error;
        const bool sameShape = upload.directory ? std::filesystem::is_directory(slot.path, error) : std::filesystem::is_regular_file(slot.path, error);
        if(!sameShape || treeBytes(slot.path) != upload.total) {
            releaseCacheEntries({hash}, kRpcHolder, 0);
            throw std::runtime_error(upload.directory ? "Replay cache directory manifest differs" : "Replay cache file differs");
        }
        return {true, slot.path.string(), upload.total};
    }
    try {
        for(const auto& file : upload.files) {
            std::ofstream output(slot.path / file.first, std::ios::binary | std::ios::trunc);
            if(!output) throw std::runtime_error("Replay cache directory file cannot be created: " + file.first);
        }
    } catch(...) {
        std::lock_guard<std::mutex> lock(gMutex);
        abortEntry(hash);
        throw;
    }
    std::lock_guard<std::mutex> lock(gMutex);
    gUploads[hash] = std::move(upload);
    return {false, cacheEntryPath(hash).string(), gUploads[hash].total};
}

std::string verifyUpload(const std::filesystem::path& staging, const Upload& upload) {
    if(!upload.directory) {
        if(upload.writtenBytes != upload.total || treeBytes(staging) != upload.total) throw std::runtime_error("Replay cache upload is incomplete");
        return sha1OfFile(staging);
    }
    std::vector<std::pair<std::string, std::filesystem::path>> named;
    for(const auto& file : upload.files) {
        const auto path = staging / file.first;
        std::error_code error;
        if(upload.written.at(file.first) != file.second || !std::filesystem::is_regular_file(std::filesystem::symlink_status(path, error))
           || std::filesystem::file_size(path, error) != file.second) {
            throw std::runtime_error("Replay cache directory upload is incomplete: " + file.first);
        }
        named.emplace_back(file.first, path);
    }
    return sha1OfNamedFiles(named);
}

}  // namespace

void useDeviceReplayCache(bool isFirmware) {
    gDeviceMode.store(isFirmware ? 2 : 1);
}

std::filesystem::path replayCacheDirectory() {
    const auto overrideDir = utility::getEnvAs<std::string>("DEPTHAI_REPLAY_CACHE", "", false);
    if(!overrideDir.empty()) return overrideDir;
    if(gDeviceMode.load() != 0) return std::filesystem::path(devicepaths::kReplayCache);
    return platform::getDaiCacheDir() / "replay-cache";
}

namespace {
std::filesystem::path cacheEntryPath(const std::string& key) {
    return replayCacheDirectory() / sanitizeReplayCacheKey(key);
}
}  // namespace

std::string cacheKeyAtPath(const std::string& path) {
    if(path.empty()) return {};
    const std::filesystem::path location(path);
    const auto key = location.filename().string();
    return validHash(key) && cacheEntryPath(key) == location ? key : std::string{};
}

CacheSlot beginCacheEntry(std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent, const CacheSlotRequest& request) {
    return beginEntry(Holder{nodeId, token}, persistent, request, true);
}

std::filesystem::path commitCacheEntry(std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent, const CacheSlotRequest& request) {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    return commitEntry(scope, Holder{nodeId, token}, persistent, request);
}

void abortCacheEntry(const std::string& key) {
    std::lock_guard<std::mutex> lock(gMutex);
    abortEntry(key);
}

void reserveCacheBytes(const std::string& key, std::uint64_t totalBytes) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto reserved = gReserved.find(key);
    if(reserved == gReserved.end()) throw std::runtime_error("Replay cache entry was not started");
    if(totalBytes <= reserved->second) return;
    Scope scope;
    const auto extra = totalBytes - reserved->second;
    ensureSpace(scope.dir, extra, extra, {});
    gReserved[key] = totalBytes;
}

void ensureCacheSpace(std::uint64_t bytes) {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    ensureSpace(scope.dir, bytes, bytes, {});
}

std::optional<std::pair<std::filesystem::path, std::uint64_t>> lookupCacheEntry(const std::string& key) {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    if(findEntry(key) == nullptr) return std::nullopt;
    saveOrRestore(scope.dir, [&] { findEntry(key)->lastUseMs = nowMs(); });
    const auto* entry = findEntry(key);
    return std::make_pair(pathOf(scope.dir, *entry), entry->sizeBytes);
}

void holdCacheEntry(const std::string& key, std::uint64_t nodeId, std::uint64_t token, std::optional<bool> persistent) {
    if(key.empty()) return;
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    if(findEntry(key) == nullptr) return;
    saveOrRestore(scope.dir, [&] { addHold(*findEntry(key), Holder{nodeId, token}, persistent); });
}

void releaseCacheEntries(const std::vector<std::string>& keys, std::uint64_t nodeId, std::uint64_t token) {
    if(keys.empty()) return;
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    releaseHolds(scope.dir, &keys, Holder{nodeId, token});
    saveIndex(scope.dir);
}

void releaseReplayNode(std::uint64_t nodeId, std::uint64_t token) {
    std::lock_guard<std::mutex> lock(gMutex);
    if(!std::filesystem::exists(replayCacheDirectory())) return;
    Scope scope;
    releaseHolds(scope.dir, nullptr, Holder{nodeId, token});
    saveIndex(scope.dir);
}

bool dropIdleCacheEntry(const std::string& key) {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    const auto* entry = findEntry(key);
    if(entry == nullptr) return true;
    if(!entry->holds.empty()) return false;
    removeFiles(scope.dir, *entry);
    auto& entries = gIndex.entries;
    entries.erase(std::remove_if(entries.begin(), entries.end(), [&](const CacheEntry& item) { return item.key == key; }), entries.end());
    saveIndex(scope.dir);
    return true;
}

ReplayCacheInfo readCacheInfo() {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    ReplayCacheInfo info;
    info.limitBytes = gIndex.limitBytes;
    info.usedBytes = usageOf(scope.dir).used;
    for(const auto& entry : gIndex.entries) {
        ReplayCacheEntry row;
        row.key = entry.key;
        row.kind = entry.kind;
        row.sourceHash = entry.sourceHash;
        row.sizeBytes = entry.sizeBytes;
        row.lastUseMs = entry.lastUseMs;
        row.inUse = !entry.holds.empty();
        info.entries.push_back(std::move(row));
    }
    return info;
}

void writeCacheLimit(std::uint64_t bytes) {
    std::lock_guard<std::mutex> lock(gMutex);
    Scope scope;
    saveOrRestore(scope.dir, [&] { gIndex.limitBytes = bytes; });
}

void clearCache() {
    std::lock_guard<std::mutex> lock(gMutex);
    if(!std::filesystem::exists(replayCacheDirectory())) return;
    Scope scope;
    std::set<std::string> busy;
    std::set<std::string> units;
    for(const auto& entry : gIndex.entries) {
        units.insert(entry.unit());
        if(!entry.holds.empty()) busy.insert(entry.unit());
    }
    for(const auto& unit : units) {
        if(busy.count(unit) == 0) eraseUnit(scope.dir, unit);
    }
    while(removeIdleScratch(scope.dir)) {
    }
    saveIndex(scope.dir);
}

void acquireCacheScratch(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    if(!isScratchName(name) || name.find_first_of("/\\") != std::string::npos) throw std::runtime_error("Replay cache scratch name is invalid");
    auto& count = gScratchLeases[name];
    if(count == std::numeric_limits<int>::max()) throw std::runtime_error("Replay cache hold count overflow");
    ++count;
}

void releaseCacheScratch(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gScratchLeases.find(name);
    if(found == gScratchLeases.end()) return;
    if(--found->second <= 0) gScratchLeases.erase(found);
}

int cacheScratchHolders(const std::string& name) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gScratchLeases.find(name);
    return found == gScratchLeases.end() ? 0 : found->second;
}

std::tuple<bool, std::string, std::uint64_t> prepareCacheUpload(const std::string& hash, std::uint64_t totalBytes) {
    if(!validHash(hash)) throw std::runtime_error("Replay cache invalid source hash");
    Upload upload;
    upload.total = totalBytes;
    return prepareUpload(hash, std::move(upload));
}

std::tuple<bool, std::string, std::uint64_t> prepareCacheDirectoryUpload(const std::string& hash, const std::map<std::string, std::uint64_t>& files) {
    if(!validHash(hash)) throw std::runtime_error("Replay cache invalid directory hash");
    if(files.empty()) throw std::runtime_error("Replay cache directory manifest is empty");
    Upload upload;
    upload.directory = true;
    upload.files = files;
    for(const auto& file : files) {
        const auto& name = file.first;
        if(name.empty() || name.front() == '.' || name.find_first_of(std::string("/\\\0", 3)) != std::string::npos) {
            throw std::runtime_error("Replay cache invalid directory filename: " + name);
        }
        if(file.second > std::numeric_limits<std::uint64_t>::max() - upload.total) throw std::runtime_error("Replay cache directory size overflow");
        upload.total += file.second;
        upload.written.emplace(name, 0);
    }
    return prepareUpload(hash, std::move(upload));
}

void writeCacheUpload(const std::string& hash, const std::string& filename, std::uint64_t offset, const std::vector<std::uint8_t>& bytes) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gUploads.find(hash);
    if(found == gUploads.end()) throw std::runtime_error("Replay cache upload was not started");
    auto& upload = found->second;
    if(upload.directory == filename.empty()) {
        throw std::runtime_error(upload.directory ? "Replay cache directory upload requires a filename" : "Replay cache upload is not a directory");
    }
    auto target = replayCacheDirectory() / stagingName(hash);
    auto declared = upload.total;
    auto* written = &upload.writtenBytes;
    if(upload.directory) {
        const auto file = upload.files.find(filename);
        if(file == upload.files.end()) throw std::runtime_error("Replay cache directory file was not declared: " + filename);
        target /= filename;
        declared = file->second;
        written = &upload.written.at(filename);
    }
    if(offset != *written || offset > declared || bytes.size() > declared - offset) {
        throw std::runtime_error("Replay cache upload chunk exceeds its file or is out of order");
    }
    std::fstream output(target, std::ios::binary | std::ios::in | std::ios::out);
    if(!output) throw std::runtime_error("Replay cache upload cannot be written: " + target.filename().string());
    output.seekp(static_cast<std::streamoff>(offset));
    output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
    output.close();
    if(!output) throw std::runtime_error("Replay cache upload write failed: " + target.filename().string());
    *written += static_cast<std::uint64_t>(bytes.size());
    if(upload.directory) upload.writtenBytes += static_cast<std::uint64_t>(bytes.size());
    logUpload(hash, upload, upload.writtenBytes);
}

void commitCacheUpload(const std::string& hash) {
    std::lock_guard<std::mutex> lock(gMutex);
    const auto found = gUploads.find(hash);
    if(found == gUploads.end()) throw std::runtime_error("Replay cache upload was not started");
    const auto upload = std::move(found->second);
    gUploads.erase(found);
    CacheSlotRequest request;
    request.key = hash;
    request.sourceHash = hash;
    request.sizeBytes = upload.total;
    request.ownsFiles = true;
    request.singleFile = !upload.directory;
    try {
        Scope scope;
        const auto staging = scope.dir / stagingName(hash);
        auto actual = verifyUpload(staging, upload);
        if(actual != hash && upload.directory && upload.files.size() == 2) {
            std::vector<std::pair<std::string, std::filesystem::path>> reversed;
            for(auto file = upload.files.rbegin(); file != upload.files.rend(); ++file) reversed.emplace_back(file->first, staging / file->first);
            if(sha1OfNamedFiles(reversed) == hash) actual = hash;
        }
        if(actual != hash) throw std::runtime_error("Replay cache hash mismatch: expected " + hash + ", got " + actual);
        commitEntry(scope, Holder{}, std::nullopt, request);
    } catch(...) {
        abortEntry(hash);
        throw;
    }
    spdlog::info("Replay cache upload {} {} bytes", hash, upload.total);
}

void abortCacheUpload(const std::string& hash) {
    std::lock_guard<std::mutex> lock(gMutex);
    if(gUploads.erase(hash) == 0) return;
    abortEntry(hash);
}

namespace {
std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files) {
    SHA1 hash;
    const char zero = 0;
    for(const auto& file : files) {
        hash.update(file.first);
        hash.update(&zero, 1);
        std::ifstream in(file.second, std::ios::binary);
        if(!in) throw std::runtime_error("ReplayVideo source cannot be read: " + file.second.string());
        hash.update(in);
    }
    return hash.final();
}
}  // namespace

std::string sha1OfFile(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::binary);
    if(!in) throw std::runtime_error("ReplayVideo source cannot be read: " + path.string());
    SHA1 hash;
    hash.update(in);
    return hash.final();
}

std::string sha1OfDirectory(const std::filesystem::path& directory) {
    std::vector<std::pair<std::string, std::filesystem::path>> files;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.' || !entry.is_regular_file()) continue;
        files.emplace_back(name, entry.path());
    }
    std::sort(files.begin(), files.end());
    return sha1OfNamedFiles(files);
}

std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata) {
    if(!std::filesystem::exists(metadata)) throw std::runtime_error("ReplayVideo metadata file is missing: " + metadata.string());
    return sha1OfNamedFiles({{file.filename().string(), file}, {metadata.filename().string(), metadata}});
}

std::string cacheContentHash(const std::filesystem::path& path) {
    if(!std::filesystem::is_directory(path)) return sha1OfFile(path);
    bool any = false;
    for(const auto& entry : std::filesystem::directory_iterator(path)) {
        const auto name = entry.path().filename().string();
        any = any || (!name.empty() && name.front() != '.' && entry.is_regular_file());
    }
    if(!any) throw std::runtime_error("Replay cache directory is empty");
    return sha1OfDirectory(path);
}

std::string decodedCacheKey(const std::string& sourceHash, const std::string& identity) {
    SHA1 hash;
    const char zero = 0;
    hash.update(sourceHash.data(), sourceHash.size());
    hash.update(&zero, 1);
    hash.update(identity.data(), identity.size());
    return hash.final();
}

}  // namespace replay
}  // namespace dai
