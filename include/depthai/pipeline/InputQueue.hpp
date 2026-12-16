#pragma once

#include <atomic>

#include "depthai/pipeline/Node.hpp"
#include "depthai/pipeline/ThreadedHostNode.hpp"

namespace dai {

class PipelineImpl;

class InputQueue {
    friend class Node::Input;
    friend class PipelineImpl;

   public:
    /**
     * @brief Send a message to the connected input
     *
     * @param msg: Message to send
     */
    void send(const std::shared_ptr<ADatatype>& msg);

    /**
     * @brief Try to send a message to the connected input, without waiting for space in the queue
     *
     * @param msg: Message to send
     * @returns True if the message was queued, false if the queue was full
     */
    bool trySend(const std::shared_ptr<ADatatype>& msg);

   private:
    explicit InputQueue(unsigned int maxSize = 16, bool blocking = false);

    class InputQueueNode : public node::ThreadedHostNode {
       public:
        InputQueueNode(unsigned int maxSize, bool blocking);

        void send(const std::shared_ptr<ADatatype>& msg);

        bool trySend(const std::shared_ptr<ADatatype>& msg);

        void onStart() override;
        void run() override;
        const char* getName() const override;
        bool isBuiltInNode() const override {
            return true;
        }

        Node::Input input{*this, {"input", DEFAULT_GROUP, DEFAULT_BLOCKING, DEFAULT_QUEUE_SIZE, {{{DatatypeEnum::Buffer, true}}}, DEFAULT_WAIT_FOR_MESSAGE}};
        Node::Output output{*this, {"output", DEFAULT_GROUP, {{{DatatypeEnum::Buffer, true}}}}};
        /// False from start() until run() returns. Pipeline stop waits for it before it forwards the rest of the queue.
        std::atomic<bool> finished{true};
    };

    inline Node::Output& getNodeOutput() {
        return inputQueueNode->output;
    }
    inline std::shared_ptr<Node> getNode() {
        return inputQueueNode;
    }

    std::shared_ptr<InputQueueNode> inputQueueNode;
};
}  // namespace dai
