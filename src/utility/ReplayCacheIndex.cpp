#include "utility/ReplayCacheIndex.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <stdexcept>
#include <tuple>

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

std::filesystem::path indexPath(const std::filesystem::path& dir) {
    return dir / "index.json";
}

nlohmann::json entryJson(const CacheEntry& entry) {
    nlohmann::json holds = nlohmann::json::array();
    for(const auto& hold : entry.holds) holds.push_back(nlohmann::json{{"node", hold.nodeId}, {"token", hold.token}, {"pid", hold.pid}});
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

CacheEntry entryFromJson(const nlohmann::json& json) {
    CacheEntry entry;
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
            entry.holds.push_back(CacheHold{hold.value("node", 0ull), hold.value("token", 0ull), hold.value("pid", static_cast<std::int64_t>(0))});
        }
    }
    return entry;
}

void hashNamedFile(SHA1& hash, const std::string& name, const std::filesystem::path& path, const std::string& unreadable) {
    const char zero = 0;
    hash.update(name);
    hash.update(&zero, 1);
    std::ifstream in(path, std::ios::binary);
    if(!in) throw std::runtime_error(unreadable + path.string());
    hash.update(in);
}

}  // namespace

CacheIndex CacheIndex::load(const std::filesystem::path& dir, std::uint64_t defaultLimit) {
    CacheIndex index;
    index.limitBytes = defaultLimit;
    std::ifstream in(indexPath(dir));
    if(!in) return index;
    nlohmann::json root;
    try {
        in >> root;
    } catch(const std::exception&) {
        return index;
    }
    index.limitBytes = root.value("limitBytes", defaultLimit);
    if(root.contains("entries")) {
        for(const auto& item : root["entries"]) index.entries.push_back(entryFromJson(item));
    }
    // A process that was killed never released its holds. Its entries are idle: eviction and clear may remove them.
    for(auto& entry : index.entries) {
        entry.holds.erase(std::remove_if(entry.holds.begin(), entry.holds.end(), [](const CacheHold& hold) { return !processAlive(hold.pid); }),
                          entry.holds.end());
    }
    return index;
}

void CacheIndex::save(const std::filesystem::path& dir) const {
    nlohmann::json rows = nlohmann::json::array();
    for(const auto& entry : entries) rows.push_back(entryJson(entry));
    nlohmann::json root{{"limitBytes", limitBytes}, {"entries", std::move(rows)}};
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

CacheEntry* CacheIndex::find(const std::string& key) {
    for(auto& entry : entries) {
        if(entry.key == key) return &entry;
    }
    return nullptr;
}

std::uint64_t CacheIndex::usedBytes() const {
    std::uint64_t total = 0;
    for(const auto& entry : entries) total += entry.sizeBytes;
    return total;
}

std::optional<std::string> CacheIndex::victim(const std::string& keep) const {
    struct Unit {
        std::uint64_t size = 0;
        std::int64_t lastUse = 0;
        bool busy = false;
    };
    std::map<std::string, Unit> units;
    for(const auto& entry : entries) {
        auto& unit = units[entry.unit()];
        unit.size += entry.sizeBytes;
        unit.lastUse = std::max(unit.lastUse, entry.lastUseMs);
        if(!entry.holds.empty()) unit.busy = true;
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

void CacheIndex::eraseUnit(const std::filesystem::path& dir, const std::string& unit) {
    for(const auto& entry : entries) {
        if(entry.unit() != unit || !entry.ownsFiles || entry.relativePath.empty()) continue;
        std::error_code error;
        std::filesystem::remove_all(dir / entry.relativePath, error);
    }
    entries.erase(std::remove_if(entries.begin(), entries.end(), [&](const CacheEntry& entry) { return entry.unit() == unit; }), entries.end());
}

CacheIndexLock::CacheIndexLock(const std::filesystem::path& dir) {
    std::filesystem::create_directories(dir);
    const auto lockPath = dir / ".index.lock";
#if defined(_WIN32)
    handle =
        CreateFileW(lockPath.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);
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

CacheIndexLock::~CacheIndexLock() {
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

void throwCacheFit(std::uint64_t needed, std::uint64_t limit, std::uint64_t freeSpace) {
    throw std::runtime_error("Replay cache needs " + std::to_string(needed) + " bytes, limit " + std::to_string(limit) + " bytes, free "
                             + std::to_string(freeSpace) + " bytes");
}

std::uint64_t freeBytes(const std::filesystem::path& dir) {
    std::error_code error;
    const auto space = std::filesystem::space(dir, error);
    if(error) return 0;
    return static_cast<std::uint64_t>(space.available);
}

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

std::string sha1OfNamedFiles(const std::vector<std::pair<std::string, std::filesystem::path>>& files) {
    SHA1 hash;
    for(const auto& file : files) hashNamedFile(hash, file.first, file.second, "ReplayVideo source cannot be read: ");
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
    std::vector<std::pair<std::string, std::filesystem::path>> files;
    for(const auto& entry : std::filesystem::directory_iterator(directory)) {
        if(!entry.is_regular_file()) continue;
        const auto name = entry.path().filename().string();
        if(name.empty() || name.front() == '.') continue;
        files.emplace_back(name, entry.path());
    }
    std::sort(files.begin(), files.end());
    return sha1OfNamedFiles(files);
}

std::string sha1OfFileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata) {
    SHA1 hash;
    hashNamedFile(hash, file.filename().string(), file, "ReplayVideo source cannot be read: ");
    hashNamedFile(hash, metadata.filename().string(), metadata, "ReplayVideo metadata file is missing: ");
    return hash.final();
}

}  // namespace replay
}  // namespace dai
