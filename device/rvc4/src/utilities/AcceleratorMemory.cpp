#include "utilities/AcceleratorMemory.hpp"

#include <algorithm>
#include <cstring>
#include <stdexcept>

#include "camera/HalBufferMemory.hpp"
#include "utilities/DmaHeapMemory.hpp"
#include "utilities/ErrorMacros.hpp"
#include "utilities/GstBufferMemory.hpp"
#include "vendor/DeviceError.hpp"

namespace dai {

namespace {
constexpr const char* UNIT = "Accelerator memory";
}

AcceleratorMemory::AcceleratorMemory(Private, dai_device_mem* mem, std::size_t size, std::shared_ptr<const void> keepAlive)
    : whole(std::make_shared<const Registration>(mem, std::move(keepAlive))), logicalSize(size) {
    dai_device_buf buf{};
    std::size_t offset = 0;
    DAI_CHECK_DEVICE(UNIT, dai_device_mem_get(mem, &buf, &offset));
    base = buf.data;
    total = buf.size;
    bufferFd = buf.fd;
}

AcceleratorMemory::AcceleratorMemory(Private, const AcceleratorMemory& parent, std::size_t offset)
    : whole(parent.whole),
      base(parent.base),
      total(parent.total),
      logicalSize(parent.logicalSize),
      currentOffset(std::min(parent.currentOffset + offset, parent.total)),
      bufferFd(parent.bufferFd) {}

dai_device_mem* AcceleratorMemory::handle() const {
    if(currentOffset == 0) return whole->mem;
    std::lock_guard<std::mutex> lock(shiftedMutex);
    if(shifted == nullptr) {
        dai_device_mem* clone = nullptr;
        DAI_CHECK_DEVICE(UNIT, dai_device_mem_clone(whole->mem, &clone));
        shifted = std::make_unique<const Registration>(clone, whole);
    }
    if(shiftedOffset != currentOffset) {
        DAI_CHECK_DEVICE(UNIT, dai_device_mem_add_offset(shifted->mem, currentOffset - shiftedOffset));
        shiftedOffset = currentOffset;
    }
    return shifted->mem;
}

std::uint8_t* AcceleratorMemory::data() {
    return base + currentOffset;
}

const std::uint8_t* AcceleratorMemory::data() const {
    return base + currentOffset;
}

std::size_t AcceleratorMemory::size() const {
    return logicalSize - currentOffset;
}

int AcceleratorMemory::fd() const {
    return bufferFd;
}

span<std::uint8_t> AcceleratorMemory::getData() {
    return {base + currentOffset, logicalSize - currentOffset};
}

span<const std::uint8_t> AcceleratorMemory::getData() const {
    return {base + currentOffset, logicalSize - currentOffset};
}

std::size_t AcceleratorMemory::getMaxSize() const {
    return total;
}

std::size_t AcceleratorMemory::getOffset() const {
    return currentOffset;
}

void AcceleratorMemory::setSize(std::size_t newSize) {
    if(newSize > getMaxSize()) {
        throw std::invalid_argument("Cannot set size larger than max size");
    }
    logicalSize = newSize;
}

void AcceleratorMemory::setOffset(std::size_t offset) {
    currentOffset = std::min(currentOffset + offset, total);
}

span<std::uint8_t> AcceleratorMemory::getOffsetData() {
    return getData();
}

span<const std::uint8_t> AcceleratorMemory::getOffsetData() const {
    return getData();
}

std::shared_ptr<OffsetMemory> AcceleratorMemory::offset(std::size_t offset) {
    return std::make_shared<AcceleratorMemory>(Private{}, *this, offset);
}

std::shared_ptr<AcceleratorMemory> AcceleratorMemory::create(std::size_t size) {
    dai_device_mem* mem = nullptr;
    DAI_CHECK_DEVICE(UNIT, dai_device_mem_alloc(size, &mem));
    return std::make_shared<AcceleratorMemory>(Private{}, mem, size, nullptr);
}

std::shared_ptr<AcceleratorMemory> AcceleratorMemory::convertZeroCopy(std::shared_ptr<Memory> data) {
    if(auto accelBuf = std::dynamic_pointer_cast<AcceleratorMemory>(data); accelBuf != nullptr) {
        return accelBuf;
    }
    int fd = -1;
    if(auto hal = std::dynamic_pointer_cast<dai::gate::HalBufferMemory>(data); hal != nullptr) {
        fd = hal->privHnd->fd;
    } else if(auto dmaHeap = std::dynamic_pointer_cast<dai::gate::DmaHeapMemory>(data); dmaHeap != nullptr) {
        fd = dmaHeap->fd();
    } else if(auto gst = std::dynamic_pointer_cast<dai::gate::GstBufferMemory>(data); gst != nullptr) {
        fd = gst_fd_memory_get_fd(gst->map.memory);
    }
    if(fd == -1) return nullptr;
    auto bytes = data->getData();
    dai_device_mem* mem = nullptr;
    DAI_CHECK_DEVICE(UNIT, dai_device_mem_import(fd, bytes.data(), bytes.size(), &mem));
    return std::make_shared<AcceleratorMemory>(Private{}, mem, bytes.size(), std::move(data));
}

std::shared_ptr<AcceleratorMemory> AcceleratorMemory::convert(std::shared_ptr<Memory> data, std::size_t size) {
    std::shared_ptr<AcceleratorMemory> accelBuf = convertZeroCopy(data);
    if(accelBuf == nullptr) {
        size = size ? size : data->getData().size();
        accelBuf = create(size);
        memcpy(accelBuf->getData().data(), data->getData().data(), std::min(size, data->getData().size()));
    }
    return accelBuf;
}

}  // namespace dai
