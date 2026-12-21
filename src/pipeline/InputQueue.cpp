#include "depthai/pipeline/InputQueue.hpp"

namespace dai {

void InputQueue::send(const std::shared_ptr<ADatatype>& msg) {
    inputQueueNode->send(msg);
}

bool InputQueue::trySend(const std::shared_ptr<ADatatype>& msg) {
    return inputQueueNode->trySend(msg);
}

InputQueue::InputQueue(unsigned int maxSize, bool blocking) : inputQueueNode(std::make_shared<InputQueueNode>(maxSize, blocking)) {}

InputQueue::InputQueueNode::InputQueueNode(unsigned int maxSize, bool blocking) : ThreadedHostNode() {
    input.setBlocking(blocking);
    input.setMaxSize(maxSize);
}

void InputQueue::InputQueueNode::onStart() {
    finished = false;
}

void InputQueue::InputQueueNode::run() {
    struct Finish {
        std::atomic<bool>& done;
        ~Finish() {
            done = true;
        }
    } finish{finished};
    while(mainLoop()) {
        output.send(input.get());
    }
}

void InputQueue::InputQueueNode::send(const std::shared_ptr<ADatatype>& msg) {
    input.send(msg);
}

bool InputQueue::InputQueueNode::trySend(const std::shared_ptr<ADatatype>& msg) {
    return input.trySend(msg);
}

const char* InputQueue::InputQueueNode::getName() const {
    return "InputQueue";
}

}  // namespace dai
