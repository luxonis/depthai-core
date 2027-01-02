#include "Platform.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>

#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    #include <iphlpapi.h>
    #include <ws2tcpip.h>
    #ifdef _MSC_VER
        #pragma comment(lib, "Ws2_32.lib")
        #pragma comment(lib, "IPHLPAPI.lib")
    #endif
#else
    #if defined(__FreeBSD__) || defined(__NetBSD__) || defined(__OpenBSD__) || defined(__bsdi__) || defined(__DragonFly__)
        #include <netinet/in.h>
    #endif
    #include <arpa/inet.h>
    #include <ifaddrs.h>
    #include <net/if.h>
    #include <sys/socket.h>
#endif

#ifdef __linux__
    #include <pthread.h>
#endif

#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    #include <windows.h>
    #include <winreg.h>
#endif

#ifndef _WIN32
    #include <fcntl.h>
    #include <sys/stat.h>
    #include <unistd.h>
#endif

#ifdef __APPLE__
    #include <sys/sysctl.h>
#endif

namespace dai {
namespace platform {

namespace {

std::filesystem::path getEnvPath(const char* name) {
    if(const char* value = std::getenv(name); value != nullptr && value[0] != '\0') {
        return std::filesystem::path(value);
    }
    return {};
}

std::filesystem::path getHomePath() {
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    auto home = getEnvPath("USERPROFILE");
    if(!home.empty()) {
        return home;
    }
    auto drive = getEnvPath("HOMEDRIVE");
    auto path = getEnvPath("HOMEPATH");
    if(!drive.empty() && !path.empty()) {
        return drive / path.relative_path();
    }
    return {};
#else
    return getEnvPath("HOME");
#endif
}

}  // namespace

uint32_t getIPv4AddressAsBinary(const std::string& address) {
    uint32_t binary = 0;
    if(address == "") {
        return 0;  // inet_addr returns 0xFFFFFFFF for an empty string
    }

#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    #if(_WIN32_WINNT <= 0x0501)
    binary = inet_addr(address.c_str());
    #else
    inet_pton(AF_INET, address.c_str(), &binary);
    #endif
#else
    inet_pton(AF_INET, address.c_str(), &binary);
#endif

    return binary;
}

std::string getIPv4AddressAsString(std::uint32_t binary) {
    char address[INET_ADDRSTRLEN] = {0};

#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    InetNtopA(AF_INET, &binary, address, sizeof(address));
#else
    inet_ntop(AF_INET, &binary, address, sizeof(address));
#endif

    return {address};
}

bool isIPv4Address(const std::string& address) {
    int parts = 0;
    size_t i = 0;
    while(true) {
        const size_t start = i;
        int value = 0;
        while(i < address.size() && i - start < 4 && std::isdigit(static_cast<unsigned char>(address[i])) != 0) {
            value = value * 10 + (address[i++] - '0');
        }
        const size_t digits = i - start;
        if(digits == 0 || digits > 3 || (digits > 1 && address[start] == '0') || value > 255) {
            return false;
        }
        if(++parts == 4) {
            return i == address.size();
        }
        if(i == address.size() || address[i] != '.') {
            return false;
        }
        ++i;
    }
}

std::string selectLocalIpAddress(const std::vector<std::string>& candidates) {
    auto isLinkLocal = [](const std::string& ip) { return ip.rfind("169.254.", 0) == 0; };
    auto preferred = std::find_if_not(candidates.begin(), candidates.end(), isLinkLocal);
    if(preferred != candidates.end()) {
        return *preferred;
    }
    return candidates.empty() ? "127.0.0.1" : candidates.front();
}

std::string getLocalIpAddress() {
    std::vector<std::string> candidates;
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    ULONG flags = GAA_FLAG_SKIP_ANYCAST | GAA_FLAG_SKIP_MULTICAST | GAA_FLAG_SKIP_DNS_SERVER;
    ULONG outBufLen = 0;

    GetAdaptersAddresses(AF_INET, flags, nullptr, nullptr, &outBufLen);
    if(outBufLen == 0) {
        return selectLocalIpAddress(candidates);
    }

    std::unique_ptr<BYTE[]> buffer(new BYTE[outBufLen]);
    PIP_ADAPTER_ADDRESSES pAddresses = reinterpret_cast<PIP_ADAPTER_ADDRESSES>(buffer.get());

    if(GetAdaptersAddresses(AF_INET, flags, nullptr, pAddresses, &outBufLen) != NO_ERROR) {
        return selectLocalIpAddress(candidates);
    }

    for(auto* pCurrAddresses = pAddresses; pCurrAddresses; pCurrAddresses = pCurrAddresses->Next) {
        if(pCurrAddresses->OperStatus != IfOperStatusUp) {
            continue;
        }

        if(pCurrAddresses->IfType == IF_TYPE_SOFTWARE_LOOPBACK) {
            continue;
        }

        for(auto* pUnicast = pCurrAddresses->FirstUnicastAddress; pUnicast; pUnicast = pUnicast->Next) {
            auto* addr = pUnicast->Address.lpSockaddr;
            if(addr->sa_family == AF_INET) {
                char ipStr[INET_ADDRSTRLEN] = {0};
                auto* sa_in = reinterpret_cast<sockaddr_in*>(addr);
                InetNtopA(AF_INET, &(sa_in->sin_addr), ipStr, sizeof(ipStr));
                std::string ip(ipStr);
                if(ip != "127.0.0.1") {
                    candidates.push_back(ip);
                }
            }
        }
    }
#else
    ifaddrs* ifaddr = nullptr;
    if(getifaddrs(&ifaddr) == -1) {
        return selectLocalIpAddress(candidates);
    }

    for(auto* ifa = ifaddr; ifa; ifa = ifa->ifa_next) {
        if(!ifa->ifa_addr || ifa->ifa_addr->sa_family != AF_INET) {
            continue;
        }
        if((ifa->ifa_flags & IFF_LOOPBACK) != 0 || (ifa->ifa_flags & IFF_UP) == 0 || (ifa->ifa_flags & IFF_RUNNING) == 0) {
            continue;
        }

        auto* sin = reinterpret_cast<sockaddr_in*>(ifa->ifa_addr);
        char ipStr[INET_ADDRSTRLEN] = {0};
        inet_ntop(AF_INET, &(sin->sin_addr), ipStr, sizeof(ipStr));
        candidates.emplace_back(ipStr);
    }

    freeifaddrs(ifaddr);
#endif
    return selectLocalIpAddress(candidates);
}

std::string getOSPlatform() {
#ifdef _WIN32
    return "Windows";
#elif __APPLE__
    return "MacOS";
#elif __linux__
    return "Linux";
#else
    return "Other";
#endif
}

std::string getOSVersion() {
#ifdef _WIN32
    HKEY key;
    if(RegOpenKeyExW(HKEY_LOCAL_MACHINE, L"SOFTWARE\\Microsoft\\Windows NT\\CurrentVersion", 0, KEY_READ, &key) == ERROR_SUCCESS) {
        wchar_t buffer[256] = {};
        DWORD bufferSize = sizeof(buffer);
        if(RegQueryValueExW(key, L"ProductName", nullptr, nullptr, reinterpret_cast<LPBYTE>(buffer), &bufferSize) == ERROR_SUCCESS) {
            RegCloseKey(key);
            std::wstring value(buffer);
            return std::string(value.begin(), value.end());
        }
        RegCloseKey(key);
    }
    return "Windows";
#elif __APPLE__
    char buffer[256] = {};
    std::size_t size = sizeof(buffer);
    if(sysctlbyname("kern.osproductversion", buffer, &size, nullptr, 0) == 0 && size > 1) {
        return std::string("macOS ") + buffer;
    }
    size = sizeof(buffer);
    if(sysctlbyname("kern.osrelease", buffer, &size, nullptr, 0) == 0 && size > 1) {
        return std::string("macOS ") + buffer;
    }
    return "macOS";
#elif __linux__
    std::ifstream osRelease("/etc/os-release");
    std::string line;
    std::string version;
    std::string versionCodename;
    std::string prettyName;
    std::string versionId;
    while(std::getline(osRelease, line)) {
        auto separator = line.find('=');
        if(separator == std::string::npos) continue;
        auto key = line.substr(0, separator);
        auto value = line.substr(separator + 1);
        if(!value.empty() && value.front() == '"' && value.back() == '"' && value.size() >= 2) {
            value = value.substr(1, value.size() - 2);
        }
        if(key == "VERSION") {
            version = value;
        } else if(key == "VERSION_CODENAME") {
            versionCodename = value;
        } else if(key == "PRETTY_NAME") {
            prettyName = value;
        } else if(key == "VERSION_ID") {
            versionId = value;
        }
    }
    if(!version.empty()) return version;
    if(!prettyName.empty()) return prettyName;
    if(!versionId.empty()) return versionId;
    if(!versionCodename.empty()) return versionCodename;
    return "Linux";
#else
    return "Other";
#endif
}

std::filesystem::path getDaiCacheDir() {
    if(auto cacheDir = getEnvPath("DEPTHAI_CACHE_DIR"); !cacheDir.empty()) {
        return cacheDir;
    }

#ifdef __linux__
    if(auto xdgCacheHome = getEnvPath("XDG_CACHE_HOME"); !xdgCacheHome.empty()) {
        return xdgCacheHome / "depthai";
    }
    if(auto home = getHomePath(); !home.empty()) {
        return home / ".cache" / "depthai";
    }
#elif defined(__APPLE__)
    if(auto home = getHomePath(); !home.empty()) {
        return home / "Library" / "Caches" / "depthai";
    }
#elif defined(_WIN32) || defined(__USE_W32_SOCKETS)
    if(auto localAppData = getEnvPath("LOCALAPPDATA"); !localAppData.empty()) {
        return localAppData / "depthai" / "cache";
    }
#endif

    return std::filesystem::current_path() / ".cache";
}

void setThreadName(JoiningThread& thread, const std::string& name) {
#ifdef __linux__
    auto handle = thread.native_handle();
    pthread_setname_np(handle, name.c_str());
#else
    (void)thread;
    (void)name;
#endif
    return;
}

std::filesystem::path getTempPath() {
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    std::random_device random;  // Not _wmktemp_s: it has only 26 names for each thread
    std::filesystem::path path;
    do {
        path = std::filesystem::temp_directory_path() / ("depthai_" + std::to_string(random()));
    } while(!std::filesystem::create_directory(path));
    return path;
#else
    char tmpTemplate[] = "/tmp/depthai_XXXXXX";
    char* tmpName = mkdtemp(tmpTemplate);
    if(tmpName == nullptr) {
        throw std::runtime_error("Failed to create a unique temporary directory");
    }
    return std::filesystem::path(std::string(tmpName) + '/');
#endif
}

std::vector<std::uint8_t> readBinaryFile(const std::filesystem::path& path) {
    const auto fail = [&path](const std::string& reason) { return std::ios_base::failure(pathToUtf8String(path) + ": " + reason); };
    std::error_code ec;
    if(std::filesystem::is_directory(path, ec)) throw fail("is a directory");
    std::ifstream input(path, std::ios::binary);
    if(!input) throw fail("could not open binary file");
    const auto size = std::filesystem::file_size(path, ec);
    if(!ec && size > 0) {
        std::vector<std::uint8_t> bytes;
        if(size > bytes.max_size() || size > static_cast<std::uintmax_t>(std::numeric_limits<std::streamsize>::max())) {
            throw fail("file too large");
        }
        bytes.resize(static_cast<std::size_t>(size));
        if(!input.read(reinterpret_cast<char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()))) {
            throw fail("could not read binary file");
        }
        return bytes;
    }
    std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
    if(input.bad()) throw fail("could not read binary file");
    return bytes;
}

std::vector<std::uint8_t> readRegularFileExact(const std::filesystem::path& path, std::size_t expectedSize) {
    const auto fail = [&path](const std::string& reason) { return std::ios_base::failure(pathToUtf8String(path) + ": " + reason); };
    const auto readExact = [&](auto readChunk) {
        std::vector<std::uint8_t> bytes;
        if(expectedSize > bytes.max_size()) throw fail("unexpected file size");
        bytes.resize(expectedSize);
        std::size_t totalRead = 0;
        while(totalRead < expectedSize) {
            const std::size_t n = readChunk(bytes.data() + totalRead, expectedSize - totalRead);
            if(n == 0) throw fail("could not read the expected bytes");
            totalRead += n;
        }
        std::uint8_t extra = 0;
        if(readChunk(&extra, 1) != 0) throw fail("could not read the expected bytes");
        return bytes;
    };
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    const HANDLE handle = CreateFileW(
        path.c_str(), GENERIC_READ, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr, OPEN_EXISTING, FILE_FLAG_OPEN_REPARSE_POINT, nullptr);
    if(handle == INVALID_HANDLE_VALUE) {
        throw fail(std::error_code(static_cast<int>(GetLastError()), std::system_category()).message());
    }
    const auto closeHandle = [](HANDLE h) { CloseHandle(h); };
    std::unique_ptr<void, decltype(closeHandle)> guard(handle, closeHandle);
    BY_HANDLE_FILE_INFORMATION attributes{};
    LARGE_INTEGER fileSize{};
    if(GetFileType(handle) != FILE_TYPE_DISK || !GetFileInformationByHandle(handle, &attributes)
       || (attributes.dwFileAttributes & (FILE_ATTRIBUTE_DIRECTORY | FILE_ATTRIBUTE_REPARSE_POINT)) != 0) {
        throw fail("could not verify a regular file");
    }
    if(!GetFileSizeEx(handle, &fileSize) || fileSize.QuadPart < 0 || static_cast<std::uintmax_t>(fileSize.QuadPart) != expectedSize) {
        throw fail("unexpected file size");
    }
    return readExact([&](std::uint8_t* dst, std::size_t count) -> std::size_t {
        const DWORD chunk = count > std::numeric_limits<DWORD>::max() ? std::numeric_limits<DWORD>::max() : static_cast<DWORD>(count);
        DWORD n = 0;
        if(!ReadFile(handle, dst, chunk, &n, nullptr)) throw fail("could not read the expected bytes");
        return n;
    });
#else
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NONBLOCK | O_NOFOLLOW);
    if(fd == -1) throw fail(std::error_code(errno, std::generic_category()).message());
    struct FdGuard {
        int fd;
        explicit FdGuard(int value) : fd(value) {}
        FdGuard(const FdGuard&) = delete;
        FdGuard& operator=(const FdGuard&) = delete;
        ~FdGuard() {
            close(fd);
        }
    } guard(fd);
    struct stat info {};
    if(fstat(fd, &info) != 0 || !S_ISREG(info.st_mode)) throw fail("could not verify a regular file");
    if(info.st_size < 0 || static_cast<std::uintmax_t>(info.st_size) != expectedSize) throw fail("unexpected file size");
    return readExact([&](std::uint8_t* dst, std::size_t count) -> std::size_t {
        ssize_t n = 0;
        do {
            n = read(fd, dst, count);
        } while(n < 0 && errno == EINTR);
        if(n < 0) throw fail("could not read the expected bytes");
        return static_cast<std::size_t>(n);
    });
#endif
}

bool checkPathExists(const std::filesystem::path& path, bool directory) {
    if(directory) {
        return std::filesystem::exists(path) && std::filesystem::is_directory(path);
    } else {
        return std::filesystem::exists(path);
    }
}

bool checkWritePermissions(const std::filesystem::path& path) {
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    if(std::filesystem::is_directory(path)) {  // _waccess() on a directory checks only existence: probe with a temporary file
        std::string uniqueName = std::to_string(std::time(nullptr)) + "_random_name";
        std::filesystem::path probe = path / uniqueName;

        HANDLE h = CreateFileW(probe.c_str(), GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);

        if(h == INVALID_HANDLE_VALUE) {
            return false;
        }

        CloseHandle(h);
        DeleteFileW(probe.c_str());

        return true;
    }
    return (_waccess(path.c_str(), 2) == 0);  // 2 = write permission
#else
    return (access(path.c_str(), W_OK) == 0);
#endif
}

bool checkReadPermissions(const std::filesystem::path& path) {
#if defined(_WIN32) || defined(__USE_W32_SOCKETS)
    if(std::filesystem::is_directory(path)) {
        HANDLE h = CreateFileW(path.c_str(),
                               FILE_LIST_DIRECTORY,
                               FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
                               nullptr,
                               OPEN_EXISTING,
                               FILE_FLAG_BACKUP_SEMANTICS,
                               nullptr);

        if(h == INVALID_HANDLE_VALUE) {
            return false;
        }

        CloseHandle(h);
        return true;
    }

    return (_waccess(path.c_str(), 4) == 0);  // 4 = read permission
#else
    return (access(path.c_str(), R_OK) == 0);
#endif
}

FSLock::FSLock(const std::filesystem::path& fname) : filename(fname), isLocked(false), threadLock(getThreadLock(fname)) {}

FSLock::~FSLock() {
    if(holding()) {
        unlock();
    }
}

void FSLock::lock() {
    threadLock.lock();

    lockPath = getLockPath(filename);

#ifdef _WIN32
    handle = CreateFileW(lockPath.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, NULL, OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, NULL);
    if(handle == INVALID_HANDLE_VALUE) {
        threadLock.unlock();
        throw std::runtime_error("Failed to open file: " + lockPath.string());
    }

    OVERLAPPED overlapped = {0};
    if(!LockFileEx(handle, LOCKFILE_EXCLUSIVE_LOCK, 0, MAXDWORD, MAXDWORD, &overlapped)) {
        CloseHandle(handle);
        handle = INVALID_HANDLE_VALUE;
        threadLock.unlock();
        throw std::runtime_error("Failed to acquire lock on file: " + lockPath.string());
    }

#else
    fd = open(lockPath.c_str(), O_RDWR | O_CREAT, 0666);
    if(fd == -1) {
        threadLock.unlock();
        throw std::runtime_error("Failed to open file: " + lockPath.string());
    }

    struct flock fl {};
    fl.l_type = F_WRLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 0;
    if(fcntl(fd, F_SETLKW, &fl) == -1) {
        close(fd);
        fd = -1;
        threadLock.unlock();
        throw std::runtime_error("Failed to acquire lock on file: " + lockPath.string());
    }
#endif

    isLocked = true;
}

void FSLock::unlock() {
#ifdef _WIN32
    OVERLAPPED overlapped = {0};
    if(!UnlockFileEx(handle, 0, MAXDWORD, MAXDWORD, &overlapped)) {
        throw std::runtime_error("Failed to release lock on file: " + lockPath.string());
    }
    CloseHandle(handle);
    handle = INVALID_HANDLE_VALUE;
#else
    struct flock fl {};
    fl.l_type = F_UNLCK;
    fl.l_whence = SEEK_SET;
    fl.l_start = 0;
    fl.l_len = 0;
    if(fcntl(fd, F_SETLK, &fl) == -1) {
        throw std::runtime_error("Failed to release lock on file: " + lockPath.string());
    }
    close(fd);
    fd = -1;
#endif

    isLocked = false;
    threadLock.unlock();
}

bool FSLock::holding() const {
    return isLocked;
}

FileLock::FileLock(const std::filesystem::path& path, bool createIfNotExists) : FSLock(path) {
    if(!createIfNotExists && !std::filesystem::exists(path)) {
        throw std::runtime_error("File does not exist: " + path.string());
    }
}

std::filesystem::path FileLock::getLockPath(const std::filesystem::path& path) {
    return path;
}

FolderLock::FolderLock(const std::filesystem::path& path) : FSLock(path) {
    if(!std::filesystem::exists(path)) {
        throw std::runtime_error("Folder does not exist: " + path.string());
    }
    if(!std::filesystem::is_directory(path)) {
        throw std::runtime_error("Path is not a folder: " + path.string());
    }
}

std::filesystem::path FolderLock::getLockPath(const std::filesystem::path& path) {
    return joinPaths(path, ".folder_lock");
}

std::unique_ptr<FileLock> FileLock::lock(const std::filesystem::path& path, bool createIfNotExists) {
    auto fileLock = std::make_unique<FileLock>(path, createIfNotExists);
    fileLock->lock();
    return fileLock;
}

std::unique_ptr<FolderLock> FolderLock::lock(const std::filesystem::path& path) {
    auto folderLock = std::make_unique<FolderLock>(path);
    folderLock->lock();
    return folderLock;
}

std::filesystem::path joinPaths(const std::filesystem::path& p1, const std::filesystem::path& p2) {
    return p1 / p2;
}

std::string pathToUtf8String(const std::filesystem::path& path) {
#ifdef _WIN32
    const auto utf8 = path.u8string();
    return {reinterpret_cast<const char*>(utf8.data()), utf8.size()};
#else
    return path.string();
#endif
}

std::string lowercase(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    return value;
}

}  // namespace platform
}  // namespace dai
