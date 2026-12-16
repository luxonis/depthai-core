#pragma once
#include <spdlog/async.h>
#include <spdlog/async_logger.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <memory>
#include <mutex>

#include "depthai/pipeline/ThreadedNode.hpp"
#include "utility/ProcessLocal.hpp"

namespace dai {
class ThreadedNode::Impl {
   public:
    static std::shared_ptr<spdlog::async_logger> makeLogger();  // on this process's log pool
    void useProcessLogPool();                                   // a node made before fork() moves its logger to the child's pool before it builds or runs
    std::shared_ptr<spdlog::async_logger> logger = makeLogger();
    std::uint64_t loggerProcessId = utility::currentProcessId();
    std::shared_ptr<std::mutex> waitMtx = std::make_shared<std::mutex>();
    /// The node whose thread runs this code, or null on any other thread.
    static const ThreadedNode*& current() {
        thread_local const ThreadedNode* node = nullptr;
        return node;
    }
};
}  // namespace dai
