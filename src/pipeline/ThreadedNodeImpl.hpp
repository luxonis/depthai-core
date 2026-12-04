#pragma once
#include <spdlog/async.h>
#include <spdlog/async_logger.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include <memory>
#include <mutex>

#include "depthai/pipeline/ThreadedNode.hpp"

namespace dai {
class ThreadedNode::Impl {
   public:
    static std::shared_ptr<spdlog::details::thread_pool> makeThreadPool();
    // Defined once in the library, so that the Python module shares it; replaced in a fork child.
    static std::shared_ptr<spdlog::details::thread_pool> threadPool;
    std::shared_ptr<spdlog::async_logger> logger =
        std::make_shared<spdlog::async_logger>("ThreadedNode", std::make_shared<spdlog::sinks::stdout_color_sink_mt>(), threadPool);
    std::shared_ptr<std::mutex> waitMtx = std::make_shared<std::mutex>();
};
}  // namespace dai
