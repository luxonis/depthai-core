#pragma once

#include "depthai/utility/ShmRing.hpp"

#if defined(__linux__)

    #include <cstring>
    #include <new>
    #include <string>
    #include <utility>

namespace dai {

inline constexpr int SHM_RING_SEAL_FUTURE_WRITE = 0x0010;  // Linux UAPI value, also needed with older libc headers.

class ShmRingWriter {
   public:
    ShmRingWriter() = default;
    ShmRingWriter(const ShmRingWriter&) = delete;
    ShmRingWriter& operator=(const ShmRingWriter&) = delete;

    ~ShmRingWriter() {
        disable();
    }

    bool ensureCapacity(size_t required) {
        if(header) return required <= header->capacity;
        if(disabled) return false;
        const auto pageSize = sysconf(_SC_PAGESIZE);
        if(pageSize < static_cast<long>(sizeof(ShmRingHeader)) || required == 0 || required > allocationBudget / SHM_RING_SLOTS) {
            disable();
            return false;
        }
        offset = static_cast<size_t>(pageSize);
        const auto capacity = ((required + offset - 1) / offset) * offset;
        const auto bytes = offset + capacity * SHM_RING_SLOTS;
        if(bytes > allocationBudget || allocated.fetch_add(bytes, std::memory_order_relaxed) > allocationBudget - bytes) {
            if(bytes <= allocationBudget) allocated.fetch_sub(bytes, std::memory_order_relaxed);
            disable();
            return false;
        }
        length = bytes;
        fd = memfd_create("depthai-xlink-ring", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if(fd >= 0 && posix_fallocate(fd, 0, static_cast<off_t>(length)) == 0) {
            void* mapping = mmap(nullptr, length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
            if(mapping != MAP_FAILED) {
                header = new(mapping) ShmRingHeader{SHM_RING_MARKER, static_cast<uint32_t>(capacity)};
                if(fcntl(fd, F_ADD_SEALS, F_SEAL_GROW | F_SEAL_SHRINK | SHM_RING_SEAL_FUTURE_WRITE | F_SEAL_SEAL) == 0) {
                    readFd = open(("/proc/self/fd/" + std::to_string(fd)).c_str(), O_RDONLY | O_CLOEXEC);
                    if(readFd >= 0) return true;
                }
            }
        }
        disable();
        return false;
    }

    std::optional<ShmRingFrameDesc> write(span<const uint8_t> data) {
        if(!header || data.empty() || data.size() > header->capacity) return {};
        for(size_t i = 0; i < SHM_RING_SLOTS; ++i) {
            const auto slot = nextSlot;
            nextSlot = (nextSlot + 1) % SHM_RING_SLOTS;
            if(!setShmRingSlotLock(fd, slot, F_WRLCK)) continue;
            auto* dst = reinterpret_cast<uint8_t*>(header) + offset + static_cast<size_t>(slot) * header->capacity;
            std::memcpy(dst, data.data(), data.size());
            const auto sequence = ++header->sequence[slot];
            if(!setShmRingSlotLock(fd, slot, F_UNLCK) || !setShmRingSlotLock(readFd, slot, F_RDLCK)) {
                disable();
                return {};
            }
            return ShmRingFrameDesc{sequence, slot, static_cast<uint32_t>(data.size())};
        }
        return {};
    }

    int pendingFd() const {
        return mapped ? -1 : readFd;
    }

    void markMapped() {
        mapped = true;
    }

    void disable() {
        if(header) munmap(std::exchange(header, nullptr), length);
        if(fd >= 0) close(std::exchange(fd, -1));
        if(readFd >= 0) close(std::exchange(readFd, -1));
        if(length) allocated.fetch_sub(std::exchange(length, 0), std::memory_order_relaxed);
        disabled = true;
    }

   private:
    static constexpr size_t allocationBudget = 256 * 1024 * 1024;
    inline static std::atomic<size_t> allocated{0};
    ShmRingHeader* header = nullptr;
    size_t length = 0;
    size_t offset = 0;
    int fd = -1;
    int readFd = -1;
    uint32_t nextSlot = 0;
    bool mapped = false;
    bool disabled = false;
};

}  // namespace dai

#endif
