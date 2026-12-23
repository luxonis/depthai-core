#pragma once

#if defined(__linux__)

    #include <fcntl.h>
    #include <sys/mman.h>
    #include <sys/stat.h>
    #include <unistd.h>

    #include <array>
    #include <atomic>
    #include <memory>
    #include <mutex>
    #include <optional>
    #include <utility>
    #include <vector>

    #include "depthai/utility/VectorMemory.hpp"

namespace dai {

inline constexpr uint32_t SHM_RING_MARKER = 0x324D4853;
inline constexpr size_t SHM_RING_SLOTS = 4;
inline constexpr uint8_t SHM_RING_SUPPORTED = 1;
inline constexpr uint8_t SHM_RING_MAPPED = 2;

struct ShmRingHeader {
    uint32_t marker = SHM_RING_MARKER;
    uint32_t capacity;
    alignas(64) std::array<uint64_t, SHM_RING_SLOTS> sequence{};
};

struct ShmRingFrameDesc {
    uint64_t sequence = 0;
    uint32_t slot = 0;
    uint32_t size = 0;
    uint32_t marker = SHM_RING_MARKER;
    uint32_t reserved = 0;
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
    static std::shared_ptr<ShmRingReader> open(int fd) {
        auto reader = std::make_shared<ShmRingReader>();
        reader->fd = fd;
        struct stat st {};
        if(fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(sizeof(ShmRingHeader))) return {};
        const auto pageSize = sysconf(_SC_PAGESIZE);
        if(pageSize < static_cast<long>(sizeof(ShmRingHeader)) || st.st_size <= pageSize) return {};
        reader->headerLength = static_cast<size_t>(pageSize);
        reader->header = mmap(nullptr, reader->headerLength, PROT_READ, MAP_SHARED, fd, 0);
        if(reader->header == MAP_FAILED) return {};
        const auto& header = *static_cast<const ShmRingHeader*>(reader->header);
        const auto payloadLength = static_cast<uintmax_t>(st.st_size - pageSize);
        if(header.marker != SHM_RING_MARKER || header.capacity == 0 || header.capacity % reader->headerLength != 0 || payloadLength > SIZE_MAX
           || header.capacity > payloadLength / SHM_RING_SLOTS)
            return {};
        reader->capacity = header.capacity;
        reader->length = reader->capacity * SHM_RING_SLOTS;
        reader->payload = mmap(nullptr, reader->length, PROT_READ | PROT_WRITE, MAP_PRIVATE, fd, pageSize);  // Writes affect only the host's private pages.
        if(reader->payload == MAP_FAILED) return {};
        return reader;
    }

    ShmRingReader() = default;
    ShmRingReader(const ShmRingReader&) = delete;
    ShmRingReader& operator=(const ShmRingReader&) = delete;

    ~ShmRingReader() {
        if(payload != MAP_FAILED) munmap(payload, length);
        if(header != MAP_FAILED) munmap(header, headerLength);
        if(fd >= 0) close(fd);
    }

    bool acquire(const ShmRingFrameDesc& desc) {
        if(desc.slot >= SHM_RING_SLOTS || desc.size > capacity) return false;
        std::lock_guard<std::mutex> guard(mutex);
        if(leased[desc.slot] || static_cast<const ShmRingHeader*>(header)->sequence[desc.slot] != desc.sequence) return false;
        leased[desc.slot] = true;
        return true;
    }

    void release(uint32_t slot, bool writable) {
        std::lock_guard<std::mutex> guard(mutex);
        if(writable && madvise(data(slot), capacity, MADV_DONTNEED) != 0) return;  // Keep the slot pinned if dirty pages could not be discarded.
        if(setShmRingSlotLock(fd, slot, F_UNLCK)) leased[slot] = false;
    }

    uint8_t* data(uint32_t slot) const {
        return static_cast<uint8_t*>(payload) + static_cast<size_t>(slot) * capacity;
    }

   private:
    int fd = -1;
    void* header = MAP_FAILED;
    void* payload = MAP_FAILED;
    size_t headerLength = 0;
    size_t length = 0;
    size_t capacity = 0;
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
        if(leased) reader->release(desc.slot, writable.load(std::memory_order_relaxed));
    }

    bool isValid() const {
        return leased;
    }

    span<uint8_t> getData() override {
        if(resized) return resized->getData();
        writable.store(true, std::memory_order_relaxed);
        return {reader->data(desc.slot), desc.size};
    }

    span<const uint8_t> getData() const override {
        if(resized) return resized->getData();
        return {reader->data(desc.slot), desc.size};
    }

    size_t getMaxSize() const override {
        return resized ? resized->getMaxSize() : desc.size;
    }

    size_t getOffset() const override {
        return 0;
    }

    void setSize(size_t size) override {
        if(!resized && size != desc.size) {
            const auto view = std::as_const(*this).getData();
            resized.emplace(std::vector<uint8_t>(view.begin(), view.end()));
        }
        if(resized) resized->setSize(size);
    }

   private:
    std::shared_ptr<ShmRingReader> reader;
    ShmRingFrameDesc desc;
    bool leased;
    std::atomic<bool> writable{false};
    std::optional<VectorMemory> resized;
};

}  // namespace dai

#endif
