#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "depthai/utility/Memory.hpp"
#include "depthai/utility/OffsetMemory.hpp"
#include "vendor/dai_device_common.h"

namespace dai {

class AcceleratorMemory final : public OffsetMemory {
    struct Private {};

    struct Registration {
        Registration(dai_device_mem* mem, std::shared_ptr<const void> keepAlive) : mem(mem), keepAlive(std::move(keepAlive)) {}
        ~Registration() {
            dai_device_mem_release(mem);
        }
        Registration(const Registration&) = delete;
        Registration& operator=(const Registration&) = delete;

        dai_device_mem* const mem;
        const std::shared_ptr<const void> keepAlive;  // Must outlive mem: the zero-copy source, or the registration that mem is a clone of
    };

   public:
    AcceleratorMemory(Private, dai_device_mem* mem, std::size_t size, std::shared_ptr<const void> keepAlive);
    AcceleratorMemory(Private, const AcceleratorMemory& parent, std::size_t offset);
    ~AcceleratorMemory() override = default;
    AcceleratorMemory(const AcceleratorMemory&) = delete;
    AcceleratorMemory& operator=(const AcceleratorMemory&) = delete;

    std::uint8_t* data();
    const std::uint8_t* data() const;

    std::size_t size() const;

    int fd() const;

    dai_device_mem* handle() const;  // Valid for the lifetime of this object; the first call at a nonzero offset registers the buffer again

    static std::shared_ptr<AcceleratorMemory> create(std::size_t size);

    static std::shared_ptr<AcceleratorMemory> convertZeroCopy(std::shared_ptr<Memory> data);  // nullptr when data is not DMA-BUF backed

    static std::shared_ptr<AcceleratorMemory> convert(std::shared_ptr<Memory> data, std::size_t size = 0);  // size: copy buffer size, 0 = the source size

    span<std::uint8_t> getData() override;
    span<const std::uint8_t> getData() const override;
    std::size_t getMaxSize() const override;
    std::size_t getOffset() const override;
    void setSize(std::size_t newSize) override;
    void setOffset(std::size_t offset) override;
    span<std::uint8_t> getOffsetData() override;
    span<const std::uint8_t> getOffsetData() const override;
    std::shared_ptr<OffsetMemory> offset(std::size_t offset) override;

   private:
    std::shared_ptr<const Registration> whole;  // Shared by all views of the buffer, always at offset 0
    mutable std::mutex shiftedMutex;
    mutable std::unique_ptr<const Registration> shifted;  // Only of this view, at shiftedOffset
    mutable std::size_t shiftedOffset = 0;
    std::uint8_t* base = nullptr;
    std::size_t total = 0;
    std::size_t logicalSize = 0;
    std::size_t currentOffset = 0;
    int bufferFd = -1;
};

}  // namespace dai
