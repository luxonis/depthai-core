#pragma once

#include <memory>

#include "depthai/pipeline/datatype/ImgFrame.hpp"
#include "pipeline/Pool.hpp"
#include "utilities/DmaHeapMemory.hpp"

namespace dai {
namespace gate {

class DmaFramePool : public Pool<ImgFrame> {
   public:
    DmaFramePool(size_t numFrames, size_t maxFrameSize) : Pool(numFrames, maxFrameSize, [](size_t size) { return std::make_shared<DmaHeapMemory>(size); }) {}

    static std::shared_ptr<DmaFramePool> create(size_t numFrames, size_t maxFrameSize) {
        return std::make_shared<DmaFramePool>(numFrames, maxFrameSize);
    }

    size_t getCapacity() const {
        return buffers->getNumBuffers();
    }

    size_t getFrameDataSize() const {
        return buffers->getBufferSize();
    }
};

}  // namespace gate
}  // namespace dai
