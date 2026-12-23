#pragma once

#include <memory>
#include <type_traits>
#include <utility>

#include "depthai/depthai.hpp"
#include "pipeline/MemoryPool.hpp"
#include "utilities/AcceleratorMemory.hpp"

namespace dai {
namespace gate {

template <typename T, typename = typename std::enable_if<std::is_base_of<dai::ADatatype, T>::value>::type>
class Pool {
   public:
    Pool(size_t numMessages, size_t maxSize, MemoryPool::Allocate allocate = &AcceleratorMemory::create)
        : buffers(std::make_shared<MemoryPool>(numMessages, maxSize, std::move(allocate))) {}

    std::shared_ptr<T> get() {
        return messageWith(buffers->get());
    }

    std::shared_ptr<T> tryGet() {
        return messageWith(buffers->tryGet());
    }

   protected:
    const std::shared_ptr<MemoryPool> buffers;

   private:
    static std::shared_ptr<T> messageWith(std::shared_ptr<Memory> buffer) {
        if(buffer == nullptr) return nullptr;
        auto message = std::make_shared<T>();
        message->data = std::move(buffer);
        return message;
    }
};

}  // namespace gate
}  // namespace dai
