#pragma once

#include <unistd.h>

#include <utility>

namespace dai {

struct FileDescriptor {
    int fd;

    explicit FileDescriptor(int fd = -1) : fd(fd) {}
    FileDescriptor(const FileDescriptor&) = delete;
    FileDescriptor& operator=(const FileDescriptor&) = delete;
    FileDescriptor(FileDescriptor&& other) noexcept : fd(std::exchange(other.fd, -1)) {}
    FileDescriptor& operator=(FileDescriptor&& other) noexcept {
        if(this != &other) {
            reset();
            fd = std::exchange(other.fd, -1);
        }
        return *this;
    }
    ~FileDescriptor() {
        reset();
    }

    void reset() {
        if(fd >= 0) {
            close(fd);
            fd = -1;
        }
    }
};

}  // namespace dai
