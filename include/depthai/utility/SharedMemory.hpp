#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <utility>
#if defined(__unix__) && !defined(__APPLE__)
    #include <fcntl.h>
    #include <sys/mman.h>
    #include <sys/stat.h>
    #include <sys/un.h>
    #include <unistd.h>
#endif

#include "depthai/utility/Memory.hpp"
#include "depthai/utility/MemoryWrappers.hpp"

namespace dai {

class SharedMemory : public Memory {
   protected:
    long fd = -1;
    void* mapping = nullptr;
    std::size_t mappedSize = 0;

    void mapFd() {
        unmapFd();
        if(fd < 0) {
            return;
        }
#if defined(__unix__) && !defined(__APPLE__)
        const std::size_t currentSize = getSize();
        if(currentSize == 0) {
            return;
        }
        void* mapped = mmap(nullptr, currentSize, PROT_READ | PROT_WRITE, MAP_SHARED, static_cast<int>(fd), 0);
        if(mapped == MAP_FAILED) {
            throw std::runtime_error("Failed to map shared memory");
        }
        mapping = mapped;
        mappedSize = currentSize;
#endif
    }

    void unmapFd() {
        if(mapping == nullptr) {
            return;
        }
#if defined(__unix__) && !defined(__APPLE__)
        munmap(mapping, mappedSize);
#endif
        mapping = nullptr;
        mappedSize = 0;
    }

    void closeFd() {
        unmapFd();
#if defined(__unix__) && !defined(__APPLE__)
        if(fd >= 0) {
            close(static_cast<int>(fd));
        }
#endif
        fd = -1;
    }

   public:
    SharedMemory() = default;
    SharedMemory(const SharedMemory&) = delete;
    SharedMemory& operator=(const SharedMemory&) = delete;

    SharedMemory(SharedMemory&& other) noexcept
        : fd(std::exchange(other.fd, -1)), mapping(std::exchange(other.mapping, nullptr)), mappedSize(std::exchange(other.mappedSize, 0)) {}

    SharedMemory& operator=(SharedMemory&& other) noexcept {
        if(this != &other) {
            closeFd();
            fd = std::exchange(other.fd, -1);
            mapping = std::exchange(other.mapping, nullptr);
            mappedSize = std::exchange(other.mappedSize, 0);
        }
        return *this;
    }

    SharedMemory(long argFd) : fd(argFd) {
        mapFd();
    }

    SharedMemory(long argFd, std::size_t size) : fd(argFd) {
        setSize(size);
    }

    SharedMemory(const char* name) {
#if defined(__unix__) && !defined(__APPLE__)
        fd = memfd_create(name, 0);
#else
        (void)name;
        fd = -1;
#endif
        mapFd();
    }

    SharedMemory(const char* name, std::size_t size) {
#if defined(__unix__) && !defined(__APPLE__)
        fd = memfd_create(name, 0);
#else
        (void)name;
        fd = -1;
#endif
        try {
            setSize(size);
        } catch(...) {
            closeFd();
            throw;
        }
    }

    ~SharedMemory() override;

    SharedMemory& operator=(long argFd) {
        if(fd != argFd) {
            closeFd();
            fd = argFd;
            mapFd();
        }
        return *this;
    }

    span<std::uint8_t> getData() override {
        if(mapping == nullptr) {
            mapFd();
        }
        return {static_cast<std::uint8_t*>(mapping), mapping != nullptr ? mappedSize : 0};
    }

    span<const std::uint8_t> getData() const override {
        return {static_cast<const std::uint8_t*>(mapping), mapping != nullptr ? mappedSize : 0};
    }

    std::size_t getMaxSize() const override {
        if(fd < 0) {
            return 0;
        }
#if defined(__unix__) && !defined(__APPLE__)
        struct stat fileStats {};
        if(fstat(static_cast<int>(fd), &fileStats) != 0 || fileStats.st_size < 0) {
            return 0;
        }
        return static_cast<std::size_t>(fileStats.st_size);
#else
        return 0;
#endif
    }

    std::size_t getOffset() const override {
        if(fd < 0) {
            return 0;
        }
#if defined(__unix__) && !defined(__APPLE__)
        const off_t pos = lseek(static_cast<int>(fd), 0, SEEK_CUR);
        return pos >= 0 ? static_cast<std::size_t>(pos) : 0;
#else
        return 0;
#endif
    }

    void setSize(std::size_t size) override {
        unmapFd();
#if defined(__unix__) && !defined(__APPLE__)
        if(fd < 0 || ftruncate(static_cast<int>(fd), static_cast<off_t>(size)) < 0) {
            if(fd >= 0) {
                try {
                    mapFd();
                } catch(const std::runtime_error&) {
                    mapping = nullptr;
                    mappedSize = 0;
                }
            }
            throw std::runtime_error("Failed to set shared memory size");
        }
#else
        (void)size;
#endif
        mapFd();
    }

    std::size_t getSize() const {
        return getMaxSize();
    }

    virtual long getFd() const {
        return fd;
    }
};

}  // namespace dai
