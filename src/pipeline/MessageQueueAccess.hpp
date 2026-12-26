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

    static bool sendWithoutCallbacks(MessageQueue& queue, const std::shared_ptr<ADatatype>& msg, std::chrono::milliseconds timeout) {
        return queue.sendWithoutCallbacks(msg, timeout);
    }

    static inline thread_local int callbackDepth = 0;  // Callbacks run under callbacksMtx; set while this thread runs them
};

}  // namespace dai
