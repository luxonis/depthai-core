#pragma once

#include <condition_variable>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <utility>

#include "depthai/utility/Memory.hpp"

namespace dai {
namespace gate {

constexpr std::size_t MAX_LENT_BUFFERS = 20;  // Buffers of one pool in the app: a full default output queue (16) and a few frames in use

class MemoryPool : public std::enable_shared_from_this<MemoryPool> {  // A buffer is free again when its memory is released: a view can outlive the message
   public:
    using Allocate = std::function<std::shared_ptr<Memory>(std::size_t)>;

    class Lease {  // The deleter of the memory that the pool gives out
       public:
        Lease(const std::shared_ptr<MemoryPool>& pool, std::shared_ptr<Memory> buffer) : pool(pool), buffer(std::move(buffer)) {}

        void operator()(Memory*) {
            if(const auto owner = pool.lock()) owner->giveBack(*this);
            buffer.reset();
        }

        bool lend() {  // To the app, which may keep it: another buffer takes its place in the pool. False: the app has too many already
            const auto owner = pool.lock();
            return owner == nullptr || owner->lend(*this);
        }

       private:
        friend class MemoryPool;
        std::weak_ptr<MemoryPool> pool;
        std::shared_ptr<Memory> buffer;
        bool lent = false;
    };

    MemoryPool(std::size_t numBuffers, std::size_t bufferSize, Allocate allocateBuffer)
        : numBuffers(numBuffers), bufferSize(bufferSize), allocate(std::move(allocateBuffer)) {
        if(numBuffers == 0 || bufferSize == 0) throw std::invalid_argument("A memory pool needs at least one buffer and a buffer size");
        for(std::size_t i = 0; i < numBuffers; ++i) available.push(allocate(bufferSize));
    }

    std::shared_ptr<Memory> get() {
        std::unique_lock<std::mutex> lock(mutex);
        returned.wait(lock, [this] { return used < numBuffers; });
        return take();
    }

    std::shared_ptr<Memory> tryGet() {
        std::lock_guard<std::mutex> lock(mutex);
        return used < numBuffers ? take() : nullptr;
    }

    std::size_t getNumBuffers() const {
        return numBuffers;
    }

    std::size_t getBufferSize() const {
        return bufferSize;
    }

   private:
    std::shared_ptr<Memory> take() {
        if(available.empty()) available.push(allocate(bufferSize));  // The app has the others
        auto buffer = std::move(available.front());
        available.pop();
        buffer->setSize(bufferSize);
        ++used;
        auto* const memory = buffer.get();
        return {memory, Lease(shared_from_this(), std::move(buffer))};
    }

    bool lend(Lease& lease) {
        std::lock_guard<std::mutex> lock(mutex);
        if(lease.lent) return true;
        if(lent == MAX_LENT_BUFFERS) return false;
        lease.lent = true;
        ++lent;
        --used;
        returned.notify_one();
        return true;
    }

    void giveBack(Lease& lease) {
        std::lock_guard<std::mutex> lock(mutex);
        --(lease.lent ? lent : used);
        available.push(std::move(lease.buffer));
        returned.notify_one();
    }

    const std::size_t numBuffers;
    const std::size_t bufferSize;
    const Allocate allocate;
    std::mutex mutex;
    std::condition_variable returned;
    std::queue<std::shared_ptr<Memory>> available;
    std::size_t used = 0;
    std::size_t lent = 0;
};

}  // namespace gate
}  // namespace dai
