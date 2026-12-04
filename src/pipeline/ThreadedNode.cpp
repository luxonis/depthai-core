#include "depthai/pipeline/ThreadedNode.hpp"

#include <spdlog/spdlog.h>

#include <exception>
#include <memory>
#include <mutex>
#include <new>
#include <optional>

#include "depthai/utility/PipelineEventDispatcher.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/Environment.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"
#include "utility/Platform.hpp"

#if defined(__unix__) || defined(__APPLE__)
    #include <pthread.h>
#endif

namespace dai {

std::shared_ptr<spdlog::details::thread_pool> ThreadedNode::Impl::makeThreadPool() {
#if defined(__unix__) || defined(__APPLE__)
    // The pool's thread exists only in the process that started it. A fork child leaks the inherited pool, whose
    // destructor would wait for that thread at exit, and starts its own for the nodes it creates.
    // shortcut: a node created before fork() keeps the inherited pool, so in the child its logs are lost and it blocks
    // once 8192 are queued; give each logger the pool of its current process if pipelines must cross a fork.
    static const int forkHandlerInstalled =
        pthread_atfork(nullptr, nullptr, [] { new(&threadPool) std::shared_ptr<spdlog::details::thread_pool>(makeThreadPool()); });
    (void)forkHandlerInstalled;
#endif
    return std::make_shared<spdlog::details::thread_pool>(8192, 1);
}

std::shared_ptr<spdlog::details::thread_pool> ThreadedNode::Impl::threadPool = ThreadedNode::Impl::makeThreadPool();

ThreadedNode::ThreadedNode() {
    pimpl = std::make_unique<Impl>();
    auto level = spdlog::level::warn;
    auto envLevel = utility::getEnvAs<std::string>("DEPTHAI_LEVEL", "");
    if(!envLevel.empty()) {
        level = Logging::parseLevel(envLevel);
    }
    pimpl->logger->set_level(level);
    pipelineEventDispatcher = std::make_unique<utility::PipelineEventDispatcher>(this->id, &pipelineEventOutput);
}

ThreadedNode::~ThreadedNode() = default;

void ThreadedNode::start() {
    DAI_CHECK_V(!isRunning(), "Node with id {} is already running. Cannot start it again. Node name: {}", id, getName());

    onStart();
    running = true;
    thread = std::thread([this]() {
        try {
            run();
        } catch(const MessageQueue::QueueException& ex) {
            auto expStr = fmt::format("Node stopped with a queue exception: {}", ex.what());
            if(pimpl->logger) {
                pimpl->logger->trace(expStr);
            } else {
                spdlog::trace(expStr);
            }
            running = false;
        } catch(const std::exception& ex) {  // also covers pybind11::error_already_set from Python run()
            auto expStr = fmt::format("Node threw exception, stopping the node. Exception message: {}", ex.what());
            if(pimpl->logger) {
                pimpl->logger->error(expStr);
            } else {
                spdlog::error(expStr);
            }
            running = false;
            stopPipeline();
        }
    });
    platform::setThreadName(thread, fmt::format("{}({})", getName(), id));
}

void ThreadedNode::wait() {
    std::lock_guard<std::mutex> lock(*pimpl->waitMtx);
    if(thread.joinable()) thread.join();
}

void ThreadedNode::stop() {
    std::exception_ptr onStopError;  // onStop() is user code: on a throw, still stop the thread, or Pipeline::wait() blocks
    try {
        onStop();
    } catch(...) {
        onStopError = std::current_exception();
    }
    running = false;
    for(auto& in : getInputRefs()) {
        in->close();
    }
    if(onStopError) {
        std::rethrow_exception(onStopError);
    }
}

void ThreadedNode::setLogLevel(dai::LogLevel level) {
    pimpl->logger->set_level(logLevelToSpdlogLevel(level, spdlog::level::warn));
}

dai::LogLevel ThreadedNode::getLogLevel() const {
    return spdlogLevelToLogLevel(pimpl->logger->level(), LogLevel::WARN);
}

bool ThreadedNode::isRunning() const {
    return running;
}

bool ThreadedNode::mainLoop() {
    this->pipelineEventDispatcher->pingMainLoopEvent();
    return isRunning();
}

utility::PipelineEventDispatcherInterface::BlockPipelineEvent ThreadedNode::blockEvent(PipelineEvent::Type type, const std::string& source, bool startNow) {
    return pipelineEventDispatcher->blockEvent(type, source, std::nullopt, startNow);
}
utility::PipelineEventDispatcherInterface::BlockPipelineEvent ThreadedNode::inputBlockEvent(bool startNow) {
    return pipelineEventDispatcher->inputBlockEvent(startNow);
}
utility::PipelineEventDispatcherInterface::BlockPipelineEvent ThreadedNode::outputBlockEvent(bool startNow) {
    return pipelineEventDispatcher->outputBlockEvent(startNow);
}

}  // namespace dai
