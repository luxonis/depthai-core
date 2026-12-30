#pragma once

#include <memory>
#include <type_traits>
#include <vector>

#include "depthai/depthai.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "utilities/AcceleratorMemory.hpp"
namespace dai {
namespace gate {

template <typename T, typename = typename std::enable_if<std::is_base_of<dai::ADatatype, T>::value>::type>
class Pool : public std::enable_shared_from_this<Pool<T>> {
   public:
    Pool(size_t numMessages, size_t maxSize) : pool(numMessages) {
        if(maxSize == 0) {
            throw std::runtime_error("Max size must be greater than 0");
        }
        if(numMessages == 0) {
            throw std::runtime_error("Number of messages must be greater than 0");
        }

        for(size_t i = 0; i < numMessages; ++i) {
            std::unique_ptr<T> msg = std::make_unique<T>();
            msg->data = AcceleratorMemory::create(maxSize);
            pool.push(std::move(msg));
        }
    }

    std::shared_ptr<T> get() {
        std::unique_ptr<T> msg;
        if(!pool.waitAndPop(msg)) {
            throw std::runtime_error("Failed to retrieve object from pool");
        }
        return wrap(std::move(msg));
    }

    std::shared_ptr<T> tryGet() {
        std::unique_ptr<T> msg;
        if(!pool.tryPop(msg)) return nullptr;
        return wrap(std::move(msg));
    }

   private:
    std::shared_ptr<T> wrap(std::unique_ptr<T> msg) {
        std::weak_ptr<Pool<T>> weak_this = this->shared_from_this();

        return std::shared_ptr<T>(msg.release(), [weak_this](T* msg) {
            std::unique_ptr<T> newMsg = std::make_unique<T>();
            newMsg->data = std::move(msg->data);
            delete msg;

            if(auto shared_this = weak_this.lock()) {
                shared_this->pool.push(std::move(newMsg));
            }
        });
    }

   private:
    dai::LockingQueue<std::unique_ptr<T>> pool;
};

}  // namespace gate
}  // namespace dai
