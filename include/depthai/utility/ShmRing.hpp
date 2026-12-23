#pragma once

#if defined(__linux__)

    #include <fcntl.h>
    #include <sys/mman.h>
    #include <sys/stat.h>
    #include <unistd.h>

    #include <array>
    #include <cstdint>
    #include <cstring>
    #include <limits>
    #include <memory>
    #include <mutex>
    #include <new>
    #include <optional>
    #include <string>
    #include <utility>
    #include <vector>

    #include "depthai/utility/VectorMemory.hpp"

namespace dai {

inline constexpr uint32_t SHM_RING_MARKER = 0x314D4853;
inline constexpr size_t SHM_RING_SLOTS = 4;

struct ShmRingHeader {
    uint32_t marker = SHM_RING_MARKER;
    uint32_t capacity;
    alignas(64) std::array<uint64_t, SHM_RING_SLOTS> sequence{};
};

struct ShmRingFrameDesc {
    uint64_t sequence;
    uint32_t slot;
    uint32_t size;
    uint32_t generation;
    uint32_t marker = SHM_RING_MARKER;
};

static_assert(sizeof(ShmRingFrameDesc) == 24);

inline bool setShmRingSlotLock(int fd, uint32_t slot, short type) {
    struct flock lock = {};
    lock.l_type = type;
    lock.l_whence = SEEK_SET;
    lock.l_start = slot;
    lock.l_len = 1;
    return fcntl(fd, F_OFD_SETLK, &lock) == 0;
}

class ShmRingReader {
   public:
    static std::shared_ptr<ShmRingReader> open(int fd, uint32_t generation) {
        auto reader = std::make_shared<ShmRingReader>();
        reader->fd = fd;
        struct stat st {};
        if(fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(sizeof(ShmRingHeader)) || static_cast<uintmax_t>(st.st_size) > SIZE_MAX) return {};
        reader->length = static_cast<size_t>(st.st_size);
        reader->mapping = mmap(nullptr, reader->length, PROT_READ, MAP_SHARED, fd, 0);
        if(reader->mapping == MAP_FAILED) return {};
        const auto& header = *static_cast<const ShmRingHeader*>(reader->mapping);
        if(header.marker != SHM_RING_MARKER || header.capacity == 0 || header.capacity > (reader->length - sizeof(header)) / SHM_RING_SLOTS) return {};
        reader->capacity = header.capacity;
        reader->generation = generation;
        return reader;
    }

    ShmRingReader() = default;
    ShmRingReader(const ShmRingReader&) = delete;
    ShmRingReader& operator=(const ShmRingReader&) = delete;

    ~ShmRingReader() {
        if(mapping != MAP_FAILED) munmap(mapping, length);
        if(fd >= 0) close(fd);
    }

    bool acquire(const ShmRingFrameDesc& desc) {
        if(desc.generation != generation || desc.slot >= SHM_RING_SLOTS || desc.size > capacity) return false;
        std::lock_guard<std::mutex> guard(mutex);
        if(leased[desc.slot] || !setShmRingSlotLock(fd, desc.slot, F_RDLCK)) return false;
        if(static_cast<const ShmRingHeader*>(mapping)->sequence[desc.slot] != desc.sequence) {
            setShmRingSlotLock(fd, desc.slot, F_UNLCK);
            return false;
        }
        leased[desc.slot] = true;
        return true;
    }

    void release(uint32_t slot) {
        std::lock_guard<std::mutex> guard(mutex);
        setShmRingSlotLock(fd, slot, F_UNLCK);
        leased[slot] = false;
    }

    const uint8_t* data(uint32_t slot) const {
        return static_cast<const uint8_t*>(mapping) + sizeof(ShmRingHeader) + static_cast<size_t>(slot) * capacity;
    }

   private:
    int fd = -1;
    void* mapping = MAP_FAILED;
    size_t length = 0;
    uint32_t capacity = 0;
    uint32_t generation = 0;
    std::mutex mutex;
    std::array<bool, SHM_RING_SLOTS> leased{};
};

class ShmRingSlotView : public Memory {
   public:
    ShmRingSlotView(std::shared_ptr<ShmRingReader> reader, ShmRingFrameDesc desc)
        : reader(std::move(reader)), desc(desc), leased(this->reader->acquire(desc)) {}
    ShmRingSlotView(const ShmRingSlotView&) = delete;
    ShmRingSlotView& operator=(const ShmRingSlotView&) = delete;

    ~ShmRingSlotView() override {
        if(leased) reader->release(desc.slot);
    }

    bool isValid() const {
        return leased;
    }

    span<uint8_t> getData() override {
        std::lock_guard<std::mutex> guard(mutex);
        if(!copy) {
            const auto* data = reader->data(desc.slot);
            copy.emplace(std::vector<uint8_t>(data, data + desc.size));
        }
        return copy->getData();
    }

    span<const uint8_t> getData() const override {
        std::lock_guard<std::mutex> guard(mutex);
        if(copy) return std::as_const(*copy).getData();
        return {reader->data(desc.slot), desc.size};
    }

    size_t getMaxSize() const override {
        std::lock_guard<std::mutex> guard(mutex);
        return copy ? copy->getMaxSize() : desc.size;
    }

    size_t getOffset() const override {
        return 0;
    }

    void setSize(size_t size) override {
        getData();
        std::lock_guard<std::mutex> guard(mutex);
        copy->setSize(size);
    }

   private:
    std::shared_ptr<ShmRingReader> reader;
    ShmRingFrameDesc desc;
    bool leased;
    mutable std::mutex mutex;
    std::optional<VectorMemory> copy;
};

class ShmRingWriter {
   public:
    ShmRingWriter() = default;
    ShmRingWriter(const ShmRingWriter&) = delete;
    ShmRingWriter& operator=(const ShmRingWriter&) = delete;

    ~ShmRingWriter() {
        reset();
    }

    bool ensureCapacity(size_t required) {
        if(header && required <= header->capacity) return true;
        if(required == 0 || required > std::numeric_limits<uint32_t>::max() || required > (SIZE_MAX - sizeof(ShmRingHeader)) / SHM_RING_SLOTS) return false;
        const size_t newLength = sizeof(ShmRingHeader) + required * SHM_RING_SLOTS;
        if(newLength > static_cast<uintmax_t>(std::numeric_limits<off_t>::max())) return false;
        int newFd = memfd_create("depthai-xlink-ring", MFD_CLOEXEC | MFD_ALLOW_SEALING);
        if(newFd < 0) return false;
        void* mapping = MAP_FAILED;
        int newReadFd = -1;
        if(ftruncate(newFd, static_cast<off_t>(newLength)) == 0) {
            mapping = mmap(nullptr, newLength, PROT_READ | PROT_WRITE, MAP_SHARED, newFd, 0);
            if(mapping != MAP_FAILED && fcntl(newFd, F_ADD_SEALS, F_SEAL_GROW | F_SEAL_SHRINK | F_SEAL_FUTURE_WRITE | F_SEAL_SEAL) == 0) {
                newReadFd = open(("/proc/self/fd/" + std::to_string(newFd)).c_str(), O_RDONLY | O_CLOEXEC);
            }
        }
        if(newReadFd < 0) {
            if(mapping != MAP_FAILED) munmap(mapping, newLength);
            close(newFd);
            return false;
        }
        reset();
        fd = newFd;
        readFd = newReadFd;
        length = newLength;
        header = new(mapping) ShmRingHeader{SHM_RING_MARKER, static_cast<uint32_t>(required)};
        ++generation;
        nextSlot = 0;
        return true;
    }

    std::optional<ShmRingFrameDesc> write(span<const uint8_t> data) {
        if(!header || data.size() > header->capacity) return {};
        for(size_t i = 0; i < SHM_RING_SLOTS; ++i) {
            const auto slot = nextSlot;
            nextSlot = (nextSlot + 1) % SHM_RING_SLOTS;
            if(!setShmRingSlotLock(fd, slot, F_WRLCK)) continue;
            auto* dst = reinterpret_cast<uint8_t*>(header) + sizeof(ShmRingHeader) + static_cast<size_t>(slot) * header->capacity;
            std::memcpy(dst, data.data(), data.size());
            const auto seq = ++header->sequence[slot];
            setShmRingSlotLock(fd, slot, F_UNLCK);
            return ShmRingFrameDesc{seq, slot, static_cast<uint32_t>(data.size()), generation};
        }
        return {};
    }

    int pendingFd() const {
        return readFd;
    }

    void markFdSent() {
        close(readFd);
        readFd = -1;
    }

   private:
    void reset() {
        if(header) munmap(header, length);
        if(fd >= 0) close(fd);
        if(readFd >= 0) close(readFd);
    }

    ShmRingHeader* header = nullptr;
    size_t length = 0;
    int fd = -1;
    int readFd = -1;
    uint32_t generation = 0;
    uint32_t nextSlot = 0;
};

}  // namespace dai

#endif
