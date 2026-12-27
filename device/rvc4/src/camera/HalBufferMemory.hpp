#pragma once

#include <hardware/camera3.h>
#include <sys/mman.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <utility>

#include "camera/CameraPool.hpp"
#include "depthai/utility/Memory.hpp"
#include "utilities/ErrorMacros.hpp"

namespace dai {
namespace gate {

class HalBufferMemory : public Memory {
   public:
    uint64_t size{0};
    camera3_stream_buffer_t buf{};
    const CameraPool::private_handle_t* privHnd{nullptr};
    std::shared_ptr<CameraPool> pool;

    HalBufferMemory(const camera3_stream_buffer_t* buffer, std::shared_ptr<CameraPool> pool) {
        buf = *buffer;
        this->pool = std::move(pool);
        privHnd = static_cast<const CameraPool::private_handle_t*>(*buffer->buffer);
        size = privHnd != nullptr ? privHnd->size : 0;
        DAI_TRACE("Reserved buffer fd=%d size=%llu", privHnd ? privHnd->fd : -1, static_cast<unsigned long long>(size));
    }
    HalBufferMemory(const HalBufferMemory&) = delete;
    HalBufferMemory& operator=(const HalBufferMemory&) = delete;
    ~HalBufferMemory() override {
        if(ownedMapping && data != nullptr) {
            munmap(data, size);
            data = nullptr;
        }
        if(pool) {
            pool->returnBuffer(&buf);
        } else {
            DAI_ERROR("pool was null");
        }
        DAI_TRACE("Released buffer fd=%d", privHnd ? privHnd->fd : -1);
    }

    span<std::uint8_t> getData() override {
        ensureMapped();
        return {data, data != nullptr ? size : 0};
    }
    span<const std::uint8_t> getData() const override {
        ensureMapped();
        return {data, data != nullptr ? size : 0};
    }
    std::size_t getSize() const {
        return size;
    }
    std::size_t getMaxSize() const override {
        return size;
    }
    std::size_t getOffset() const override {
        return 0;
    }
    void setSize(std::size_t newSize) override {
        fprintf(stderr, "Set size not implemented for HalBufferMemory, ignoring call!!!\n");
    }

   private:
    mutable std::once_flag mapOnce;
    mutable uint8_t* data{nullptr};
    mutable bool ownedMapping{false};

    void ensureMapped() const {
        std::call_once(mapOnce, [this]() {
            if(privHnd == nullptr || privHnd->fd < 0 || size == 0) {
                return;
            }
            if(pool) {
                if(void* cached = pool->getMappedAddress(&buf, size); cached != nullptr) {
                    data = static_cast<uint8_t*>(cached);
                    ownedMapping = false;
                    return;
                }
            }
            void* mappedBuffer = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, privHnd->fd, 0);
            if(mappedBuffer == MAP_FAILED) {
                fprintf(stderr, "Unable to map HalBufferMemory fd -> memory\n");
                return;
            }
            data = static_cast<uint8_t*>(mappedBuffer);
            ownedMapping = true;
        });
    }
};

}  // namespace gate
}  // namespace dai

#undef DEBUG
