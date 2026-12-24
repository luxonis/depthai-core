#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "depthai/common/FrameEvent.hpp"
#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "depthai/utility/LockingQueue.hpp"
#include "utilities/DmaHeapMemory.hpp"

namespace dai {
namespace gate {

class DmaFramePool : public std::enable_shared_from_this<DmaFramePool> {
   public:
    DmaFramePool() = delete;
    DmaFramePool(const DmaFramePool&) = delete;
    DmaFramePool& operator=(const DmaFramePool&) = delete;

    static std::shared_ptr<DmaFramePool> create(size_t numFrames, size_t maxFrameSize, std::string heapPath = DmaHeapMemory::kDefaultHeapPath) {
        return std::shared_ptr<DmaFramePool>(new DmaFramePool(numFrames, maxFrameSize, std::move(heapPath)));
    }

    std::shared_ptr<ImgFrame> get() {
        auto frame = popOrAllocate();
        if(!frame && !availableFrames.waitAndPop(frame)) {
            throw std::runtime_error("Failed to retrieve ImgFrame from pool");
        }

        auto self = shared_from_this();
        return std::shared_ptr<ImgFrame>(frame.get(), [self, frame = std::move(frame)](ImgFrame*) mutable {
            dai::gate::DmaFramePool::resetFrame(*frame);
            self->availableFrames.push(std::move(frame));
        });
    }

    std::shared_ptr<ImgFrame> tryGet(std::chrono::milliseconds timeout = std::chrono::milliseconds(0)) {
        auto frame = popOrAllocate();
        if(!frame && !availableFrames.tryWaitAndPop(frame, timeout)) {
            return {};
        }

        auto self = shared_from_this();
        return std::shared_ptr<ImgFrame>(frame.get(), [self, frame = std::move(frame)](ImgFrame*) mutable {
            dai::gate::DmaFramePool::resetFrame(*frame);
            self->availableFrames.push(std::move(frame));
        });
    }

    size_t getCapacity() const {
        return numFrames;
    }

    size_t getFrameDataSize() const {
        return maxFrameSize;
    }

   private:
    DmaFramePool(size_t numFrames, size_t maxFrameSize, std::string heapPath)
        : availableFrames(numFrames), numFrames(numFrames), maxFrameSize(maxFrameSize), heapPath(std::move(heapPath)) {
        if(numFrames == 0) {
            throw std::invalid_argument("DmaFramePool requires at least one frame");
        }
        if(maxFrameSize == 0) {
            throw std::invalid_argument("DmaFramePool requires a non-zero frame size");
        }
    }

    std::shared_ptr<ImgFrame> popOrAllocate() {  // nullptr: the pool is at its limit and all of its frames are in use
        std::shared_ptr<ImgFrame> frame;
        if(availableFrames.tryPop(frame)) return frame;
        std::lock_guard lock(allocationMutex);
        if(numAllocated == numFrames) return nullptr;
        frame = std::make_shared<ImgFrame>();
        frame->data = std::make_shared<DmaHeapMemory>(maxFrameSize, heapPath);
        resetFrame(*frame);
        ++numAllocated;
        return frame;
    }

    static void resetFrame(ImgFrame& frame) {
        if(frame.data != nullptr) {
            frame.data->setSize(frame.data->getMaxSize());
            auto offsetMem = std::dynamic_pointer_cast<OffsetMemory>(frame.data);
            if(offsetMem != nullptr) {
                offsetMem->setOffset(0);
            }
        }
        frame.sequenceNum = 0;
        frame.ts = {};
        frame.tsDevice = {};
        frame.fb = {};
        frame.sourceFb = {};
        frame.cam = {};
        frame.category = 0;
        frame.instanceNum = 0;
        frame.event = dai::FrameEvent::NONE;
        frame.transformation = {};
    }

    dai::LockingQueue<std::shared_ptr<ImgFrame>> availableFrames;
    std::mutex allocationMutex;
    size_t numAllocated{0};  // guarded by allocationMutex
    size_t numFrames{0};
    size_t maxFrameSize{0};
    std::string heapPath;
};

}  // namespace gate
}  // namespace dai
