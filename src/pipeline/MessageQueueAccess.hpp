#pragma once

#include <memory>

#include "depthai/pipeline/MessageQueue.hpp"

namespace dai {

struct MessageQueueAccess {
    static std::shared_ptr<ADatatype> popQueued(MessageQueue& queue) {  // Also after close, where the public getters throw
        std::shared_ptr<ADatatype> message;
        if(!queue.queue.tryPop(message)) return nullptr;
        return message;
    }
};

}  // namespace dai
