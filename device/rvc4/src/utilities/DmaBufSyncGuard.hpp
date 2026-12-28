#pragma once

#include <linux/dma-buf.h>
#include <sys/ioctl.h>

#include <cerrno>
#include <cstdint>
#include <memory>

#include "depthai/utility/Memory.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "utilities/AcceleratorMemory.hpp"

namespace dai {
namespace gate {

class DmaBufSyncGuard {
   public:
    DmaBufSyncGuard(int fd, std::uint64_t accessFlags) noexcept : fd(fd), accessFlags(accessFlags) {
        if(fd >= 0) {
            synced = runSync(DMA_BUF_SYNC_START | accessFlags);
        }
    }

    ~DmaBufSyncGuard() noexcept {
        if(synced) {
            (void)runSync(DMA_BUF_SYNC_END | accessFlags);
        }
    }

    DmaBufSyncGuard(const DmaBufSyncGuard&) = delete;
    DmaBufSyncGuard& operator=(const DmaBufSyncGuard&) = delete;

    bool ok() const noexcept {
        return fd < 0 || synced;
    }

   private:
    bool runSync(std::uint64_t flags) const noexcept {
        dma_buf_sync sync{};
        sync.flags = flags;
        int rc = 0;
        do {
            rc = ioctl(fd, DMA_BUF_IOCTL_SYNC, &sync);
        } while(rc < 0 && (errno == EINTR || errno == EAGAIN));
        return rc == 0;
    }

    int fd{-1};
    std::uint64_t accessFlags{0};
    bool synced{false};
};

inline int getReadableDmaBufFd(const std::shared_ptr<Memory>& mem) {
    if(!mem) {
        return -1;
    }
    std::shared_ptr<Memory> unwrapped = mem;
    if(auto offsetMem = std::dynamic_pointer_cast<OffsetMemory>(mem); offsetMem != nullptr) {
        if(auto inner = ConvertedOffsetMemory::cast<Memory>(offsetMem); inner != nullptr) {
            unwrapped = std::move(inner);
        }
    }
    if(const auto* accel = dynamic_cast<const AcceleratorMemory*>(unwrapped.get()); accel != nullptr) {
        return accel->fd();
    }
    return AcceleratorMemory::dmaBufFd(*unwrapped);
}

inline span<const std::uint8_t> getReadableMemorySpan(const Memory& mem) {
    if(const auto* offsetMem = dynamic_cast<const OffsetMemory*>(&mem); offsetMem != nullptr) {
        return offsetMem->getOffsetData();
    }
    return mem.getData();
}

}  // namespace gate
}  // namespace dai
