#pragma once

#include <functional>
#include <memory>

#include "depthai/pipeline/MessageQueue.hpp"

namespace dai {

struct MessageQueueAccess {
    static std::shared_ptr<ADatatype> popQueued(MessageQueue& queue) {  // Also after close, where the public getters throw
        std::shared_ptr<ADatatype> message;
        if(!queue.queue.tryPop(message)) return nullptr;
        return message;
    }
    static void setDropGroups(MessageQueue& queue, std::shared_ptr<DropGroups> groups, std::function<void()> onPop) {
        queue.dropGroups = std::move(groups);
        queue.queue.setOnPop(std::move(onPop));
    }
    static void deliver(MessageQueue& queue, const std::shared_ptr<ADatatype>& message) {  // a drop group hands out a frame of a complete set
        queue.queue.push(message, [&queue](LockingQueueState state, size_t size) { queue.pingInputEvent(state, size); });
        queue.notifyListeners();
    }
    static void callCallbacks(MessageQueue& queue, const std::shared_ptr<ADatatype>& message) {
        queue.callCallbacks(message);
    }
    static size_t removeQueued(MessageQueue& queue, const std::function<bool(const std::shared_ptr<ADatatype>&)>& predicate) {
        return queue.queue.removeIf(predicate);
    }
};

}  // namespace dai
