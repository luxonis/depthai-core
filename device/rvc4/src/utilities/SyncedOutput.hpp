#pragma once

#include <algorithm>
#include <memory>

#include "depthai/pipeline/Node.hpp"

namespace dai {
namespace gate {

inline bool canSendSyncedOutput(Node::Output& output) {  // A full blocking queue skips the message for all consumers: they stay in step
    const auto hasRoom = [](const MessageQueue* queue) { return queue == nullptr || !queue->getBlocking() || !queue->isFull(); };
    const auto inputs = output.getConnections();
    const auto queues = output.getQueueConnections();
    return std::all_of(inputs.begin(), inputs.end(), [&](const auto& connection) { return hasRoom(connection.in); })
           && std::all_of(queues.begin(), queues.end(), [&](const auto& connection) { return hasRoom(connection.queue.get()); });
}

inline bool trySendSyncedOutput(Node::Output& output, const std::shared_ptr<ADatatype>& msg) {
    return canSendSyncedOutput(output) && output.trySend(msg);
}

}  // namespace gate
}  // namespace dai
