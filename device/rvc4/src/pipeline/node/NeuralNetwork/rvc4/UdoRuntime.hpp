#pragma once

#include <signal.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <map>
#include <mutex>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "SNPE/SNPEFactory.hpp"
#include "SNPE/SNPEUtil.h"
#include "depthai/properties/NeuralNetworkProperties.hpp"

namespace dai::gate {

class UdoRuntime {  // SNPE cannot unregister a package, so packages stay registered until the process exits
   public:
    using Loader = std::function<std::vector<uint8_t>(const std::string& uri)>;

    static UdoRuntime& get() {  // Call in main() before any pipeline is built: the constructor changes the environment that SNPE reads
        static UdoRuntime instance;
        return instance;
    }

    void registerArchivePackages(const std::vector<NeuralNetworkProperties::UDOPackage>& packages,
                                 const std::map<std::string, std::string>& uris,
                                 const Loader& load) {
        std::vector<Package> stagedPackages;  // Every library is read and checked before anything is staged or registered
        for(const auto& udoPackage : packages) {
            if(udoPackage.dspImplementations.empty()) {
                throw std::runtime_error("NNArchive UDO package " + udoPackage.registration + " has no DSP implementation");
            }
            Package package;
            const auto read = [&](const std::string& path, bool registration) {
                const auto name = libraryName(path);
                const auto uri = uris.find(path);
                if(uri == uris.end()) throw std::runtime_error("Missing NNArchive UDO asset URI: " + path);
                auto bytes = load(uri->second);
                auto* files = &package.files;
                const auto machine = elfMachine(bytes);
                if(machine != Machine::OTHER && !containsProgramSegments(bytes)) {
                    throw std::runtime_error("NNArchive UDO library " + path + " is truncated or damaged: the file ends before its ELF program segments");
                }
                if(registration) {
                    if(machine != Machine::AARCH64) throw std::runtime_error("NNArchive UDO library is not a compatible AArch64 ELF shared library: " + path);
                } else if(machine == Machine::AARCH64) {
                    if(!isPrepareLibraryName(name)) {
                        throw std::runtime_error("NNArchive UDO DSP library " + path
                                                 + " is an AArch64 library. SNPE loads the AArch64 build of a DSP library only to prepare the "
                                                   "network, under the name <DSP library>_AltPrep.so");
                    }
                    files = &package.prepareFiles;
                } else if(machine != Machine::HEXAGON) {
                    throw std::runtime_error("NNArchive UDO DSP library is not a compatible Hexagon DSP or AArch64 _AltPrep ELF shared library: " + path);
                }
                const auto existing = files->find(name);
                if(existing != files->end() && existing->second != bytes) throw std::runtime_error("Conflicting NNArchive UDO library name: " + name);
                files->emplace(name, std::move(bytes));
                return name;
            };
            package.registration = read(udoPackage.registration, true);
            for(const auto& path : udoPackage.dspImplementations) read(path, false);
            if(package.files.size() < 2) {
                throw std::runtime_error("NNArchive UDO package " + udoPackage.registration + " has no Hexagon DSP implementation");
            }
            stagedPackages.push_back(std::move(package));
        }

        std::lock_guard<std::mutex> lock(mutex);
        if(directory.empty()) throw std::runtime_error("Could not create the NNArchive UDO directory: " + directoryError);
        for(const auto& package : stagedPackages) stageAndRegister(package);
    }

    void registerSystemPackage(const std::filesystem::path& registration) {
        auto bytes = readFile(registration);
        const auto name = registration.filename().string();
        std::lock_guard<std::mutex> lock(mutex);
        if(isRegistered(name, bytes)) return;  // An archive may have registered the same package from its staged copy
        addOpPackage(registration);
        registered.emplace(name, std::move(bytes));
    }

    ~UdoRuntime() {
        std::error_code error;
        for(const auto& path : preparedFiles) std::filesystem::remove(path, error);  // The prepare directory itself belongs to the gate
        if(!directory.empty()) std::filesystem::remove_all(directory, error);
    }
    UdoRuntime(const UdoRuntime&) = delete;
    UdoRuntime& operator=(const UdoRuntime&) = delete;
    UdoRuntime(UdoRuntime&&) = delete;
    UdoRuntime& operator=(UdoRuntime&&) = delete;

   private:
    static constexpr const char* DIRECTORY_PREFIX = ".depthai-udo-";
    static constexpr const char* PREPARE_DIRECTORY = ".depthai-udo-prepare";  // The gate's on_start creates it and puts it on LD_LIBRARY_PATH
    static constexpr const char* PREPARE_SUFFIX = "_AltPrep.so";              // SNPE loads this AArch64 build of a DSP library to prepare a DLC on the CPU
    static constexpr std::size_t ELF32_HEADER_SIZE = 52;
    static constexpr std::size_t ELF64_HEADER_SIZE = 64;

    enum class Machine { OTHER, HEXAGON, AARCH64 };

    struct Package {
        std::string registration;
        std::map<std::string, std::vector<uint8_t>> files;         // Registration and Hexagon DSP libraries by file name
        std::map<std::string, std::vector<uint8_t>> prepareFiles;  // AArch64 _AltPrep libraries by file name
    };

    std::filesystem::path directory;
    std::string directoryError;
    std::vector<std::filesystem::path> searchPath;  // Directories that fastrpc searches for a CDSP library, except the staging directory
    std::filesystem::path prepareDirectory;
    std::string prepareError;
    std::vector<std::filesystem::path> loaderPath;  // Directories that the dynamic loader searches, except the prepare directory
    std::vector<std::filesystem::path> preparedFiles;
    std::mutex mutex;
    std::map<std::string, std::vector<uint8_t>> registered;  // Registration library file name -> its bytes

    UdoRuntime() {
        static constexpr const char* FASTRPC_DEFAULT_PATH = ";/usr/lib/rfsa/adsp;/dsp;";  // Searched after the entries of the variable
        static constexpr const char* DOMAIN_DIRECTORY = "cdsp";                           // SNPE and this firmware use only the CDSP
        const std::string variable = std::getenv("DSP_LIBRARY_PATH") != nullptr ? "DSP_LIBRARY_PATH" : "ADSP_LIBRARY_PATH";
        const char* const previous = std::getenv(variable.c_str());  // fastrpc ignores ADSP_LIBRARY_PATH if DSP_LIBRARY_PATH is set, even empty
        const auto allPaths = std::string(previous ? previous : "") + ";" + FASTRPC_DEFAULT_PATH;
        const auto addSearchDirectory = [this](const std::filesystem::path& searchDirectory) {
            if(std::find(searchPath.begin(), searchPath.end(), searchDirectory) == searchPath.end()) searchPath.push_back(searchDirectory);
        };
        for(std::size_t start = 0; start <= allPaths.size();) {
            const auto end = std::min(allPaths.find(';', start), allPaths.size());
            const auto entry = allPaths.substr(start, end - start);
            start = end + 1;
            if(entry.empty()) {  // fastrpc opens the bare file name, in the working directory
                std::error_code error;
                const auto workingDirectory = std::filesystem::current_path(error);
                if(!error) addSearchDirectory(workingDirectory);
            } else {
                addSearchDirectory(std::filesystem::path(entry) / DOMAIN_DIRECTORY);  // fastrpc tries <entry>/cdsp before <entry>
                addSearchDirectory(entry);
            }
        }

        std::error_code error;
        const auto base = std::filesystem::read_symlink("/proc/self/exe", error).parent_path();  // The gate's on_destroy.sh cleans up here after a kill
        if(error) {
            directoryError = "could not find the firmware directory: " + error.message();
            prepareError = directoryError;
            return;
        }
        findPrepareDirectory(base / PREPARE_DIRECTORY);
        removeStaleDirectories(base);
        auto pattern = (base / (DIRECTORY_PREFIX + std::to_string(getpid()) + "-XXXXXX")).string();
        if(mkdtemp(pattern.data()) == nullptr) {
            directoryError = std::strerror(errno);
            return;
        }
        const auto libraryPath = previous ? pattern + ";" + previous : pattern;  // fastrpc appends its default entries itself
        if(setenv(variable.c_str(), libraryPath.c_str(), 1) != 0) {
            directoryError = "could not add it to " + variable + ": " + std::strerror(errno);
            std::filesystem::remove(pattern, error);
            return;
        }
        directory = pattern;
    }

    void findPrepareDirectory(const std::filesystem::path& candidate) {
        const auto value = std::getenv("LD_LIBRARY_PATH");
        const std::string libraryPath = std::string(value ? value : "") + ":/lib:/usr/lib";  // glibc's default directories follow LD_LIBRARY_PATH
        bool listed = false;  // The loader reads LD_LIBRARY_PATH only at process start and caches directories it found missing
        for(std::size_t start = 0; start <= libraryPath.size();) {
            const auto end = std::min(libraryPath.find_first_of(":;", start), libraryPath.size());  // glibc separates entries with ':' or ';'
            const auto entry = libraryPath.substr(start, end - start);
            start = end + 1;
            std::error_code error;
            const auto directoryPath = entry.empty() ? std::filesystem::current_path(error) : std::filesystem::path(entry).lexically_normal();
            if(directoryPath.empty()) continue;
            if(std::filesystem::equivalent(directoryPath, candidate, error)) {  // The entry may name the directory through a symlink
                listed = true;
            } else if(std::find(loaderPath.begin(), loaderPath.end(), directoryPath) == loaderPath.end()) {
                loaderPath.push_back(directoryPath);
            }
        }
        std::error_code error;
        if(!listed) {
            prepareError = candidate.string()
                           + " is not an existing directory on LD_LIBRARY_PATH. The gate's on_start (scripts/custom_scripts.py) creates it; "
                             "check the gate log";
        } else if(!std::filesystem::is_directory(candidate, error)) {
            prepareError = candidate.string() + " is not a directory";
        } else {
            prepareDirectory = candidate;
        }
    }

    static void removeStaleDirectories(const std::filesystem::path& base) {  // Never throws: it runs at firmware startup
        std::error_code error;
        for(std::filesystem::directory_iterator entry(base, error), end; !error && entry != end; entry.increment(error)) {
            const auto name = entry->path().filename().string();
            if(name.rfind(DIRECTORY_PREFIX, 0) != 0) continue;
            const auto pid = std::strtol(name.c_str() + std::strlen(DIRECTORY_PREFIX), nullptr, 10);
            if(pid <= 0 || pid == getpid() || kill(static_cast<pid_t>(pid), 0) == 0 || errno != ESRCH) continue;
            std::error_code removeError;
            std::filesystem::remove_all(entry->path(), removeError);
        }
    }

    static std::vector<uint8_t> readFile(const std::filesystem::path& path) {
        std::ifstream input(path, std::ios::binary);
        if(!input) throw std::runtime_error("Could not read UDO library: " + path.string());
        std::vector<uint8_t> bytes{std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
        if(input.bad()) throw std::runtime_error("Could not read UDO library: " + path.string());
        return bytes;
    }

    static std::string libraryName(const std::string& path) {
        const auto name = std::filesystem::path(path).filename().string();  // SNPE and the DSP use only the file name of a library
        if(name.empty() || name == "." || name == ".." || path.find('\0') != std::string::npos) {
            throw std::runtime_error("Invalid NNArchive UDO library path: " + path);
        }
        return name;
    }

    static Machine elfMachine(const std::vector<uint8_t>& bytes) {  // A little-endian ELF shared library
        if(bytes.size() < ELF32_HEADER_SIZE || bytes[0] != 0x7f || bytes[1] != 'E' || bytes[2] != 'L' || bytes[3] != 'F' || bytes[5] != 1 || bytes[6] != 1
           || bytes[16] != 3 || bytes[17] != 0 || bytes[19] != 0) {
            return Machine::OTHER;
        }
        if(bytes[4] == 1 && bytes[18] == 164) return Machine::HEXAGON;                                       // ELFCLASS32, EM_HEXAGON
        if(bytes[4] == 2 && bytes[18] == 183 && bytes.size() >= ELF64_HEADER_SIZE) return Machine::AARCH64;  // ELFCLASS64, EM_AARCH64
        return Machine::OTHER;
    }

    static uint64_t readUnsigned(const std::vector<uint8_t>& bytes, std::size_t offset, std::size_t size) {  // Little-endian; the caller checks the bounds
        uint64_t value = 0;
        for(std::size_t i = size; i > 0; --i) value = (value << 8U) | bytes[offset + i - 1];
        return value;
    }

    static bool containsProgramSegments(const std::vector<uint8_t>& bytes) {  // dlopen crashes with SIGBUS if the file ends before a segment
        const bool elf64 = bytes[4] == 2;
        const std::size_t wordSize = elf64 ? 8 : 4;
        const auto tableOffset = readUnsigned(bytes, elf64 ? 32 : 28, wordSize);  // e_phoff
        const auto entrySize = readUnsigned(bytes, elf64 ? 54 : 42, 2);           // e_phentsize
        const auto count = readUnsigned(bytes, elf64 ? 56 : 44, 2);               // e_phnum
        if(count == 0) return true;                                               // The loader rejects a library without program headers with an error
        const uint64_t size = bytes.size();
        if(entrySize != (elf64 ? 56U : 32U) || tableOffset > size || count * entrySize > size - tableOffset) return false;
        for(uint64_t index = 0; index < count; ++index) {
            const auto header = static_cast<std::size_t>(tableOffset + index * entrySize);
            const auto offset = readUnsigned(bytes, header + (elf64 ? 8 : 4), wordSize);      // p_offset
            const auto fileSize = readUnsigned(bytes, header + (elf64 ? 32 : 16), wordSize);  // p_filesz
            if(offset > size || fileSize > size - offset) return false;
        }
        return true;
    }

    static bool isPrepareLibraryName(const std::string& name) {
        const std::string suffix = PREPARE_SUFFIX;
        return name.size() > suffix.size() && name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0;
    }

    static void addOpPackage(const std::filesystem::path& registration) {
        if(!Snpe_Util_AddOpPackage(registration.c_str())) {
            const auto lastError = Snpe_Util_GetLastError();
            const std::string error = lastError && *lastError ? lastError
                                                              : "SNPE gave no reason. Check that the package was built for this SNPE version and that no "
                                                                "other registered package declares the same UDO package name";
            throw std::runtime_error("Could not register UDO package " + registration.filename().string() + " with SNPE "
                                     + zdl::SNPE::SNPEFactory::getLibraryVersion().toString() + ": " + error);
        }
    }

    bool isRegistered(const std::string& name, const std::vector<uint8_t>& bytes) const {  // Call with mutex held
        const auto package = registered.find(name);
        if(package == registered.end()) return false;
        if(package->second != bytes) throw std::runtime_error("Conflicting UDO registration library name: " + name);
        return true;
    }

    static void stage(const std::filesystem::path& stagingDirectory,
                      const std::vector<std::filesystem::path>& otherDirectories,
                      const std::string& name,
                      const std::vector<uint8_t>& bytes,
                      std::vector<std::filesystem::path>& created) {
        for(const auto& otherDirectory : otherDirectories) {  // A staged library must never shadow a different device library
            const auto other = otherDirectory / name;
            std::error_code error;
            if(std::filesystem::is_regular_file(other, error) && readFile(other) != bytes) {
                throw std::runtime_error("NNArchive UDO library " + name + " conflicts with the device library " + other.string()
                                         + ": give it a distinct file name");
            }
        }
        const auto path = stagingDirectory / name;
        if(std::filesystem::exists(path)) {
            if(readFile(path) != bytes) throw std::runtime_error("Conflicting NNArchive UDO library name: " + name);
            return;
        }
        created.push_back(path);
        std::ofstream output(path, std::ios::binary);
        output.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        output.close();
        if(!output) throw std::runtime_error("Could not write NNArchive UDO library: " + path.string());
    }

    void stageAndRegister(const Package& package) {  // Call with mutex held
        std::vector<std::filesystem::path> created;
        std::vector<std::filesystem::path> createdPrepare;
        try {
            for(const auto& file : package.files) stage(directory, searchPath, file.first, file.second, created);
            if(!package.prepareFiles.empty() && prepareDirectory.empty()) {
                throw std::runtime_error("NNArchive UDO library " + package.prepareFiles.begin()->first
                                         + " needs the directory for libraries that prepare the network: " + prepareError);
            }
            for(const auto& file : package.prepareFiles) stage(prepareDirectory, loaderPath, file.first, file.second, createdPrepare);
            const auto& bytes = package.files.at(package.registration);
            if(!isRegistered(package.registration, bytes)) {
                addOpPackage(directory / package.registration);
                registered.emplace(package.registration, bytes);
            }
        } catch(...) {  // Keep the files of packages that registered earlier; remove only new ones
            for(const auto& path : created) {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
            for(const auto& path : createdPrepare) {
                std::error_code error;
                std::filesystem::remove(path, error);
            }
            throw;
        }
        preparedFiles.insert(preparedFiles.end(), createdPrepare.begin(), createdPrepare.end());
    }
};

}  // namespace dai::gate
