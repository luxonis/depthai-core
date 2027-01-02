#include "depthai/pipeline/ThreadedNode.hpp"

#include <spdlog/spdlog.h>

#include <exception>
#include <memory>
#include <mutex>
#include <optional>

#include "depthai/utility/PipelineEventDispatcher.hpp"
#include "pipeline/ThreadedNodeImpl.hpp"
#include "utility/Environment.hpp"
#include "utility/ErrorMacros.hpp"
#include "utility/Logging.hpp"
#include "utility/Platform.hpp"
#include "utility/ProcessLocal.hpp"

namespace dai {

namespace {

struct LogPool {
    std::shared_ptr<spdlog::details::thread_pool> pool = std::make_shared<spdlog::details::thread_pool>(8192, 1);
};

}  // namespace

std::shared_ptr<spdlog::async_logger> ThreadedNode::Impl::makeLogger() {
    return std::make_shared<spdlog::async_logger>(
        "ThreadedNode",
        spdlog::sinks_init_list{Logging::getInstance().callbackSink, std::make_shared<spdlog::sinks::stdout_color_sink_mt>()},
        utility::processLocal<LogPool>().pool);
}

void ThreadedNode::Impl::useProcessLogPool() {
    if(loggerProcessId == utility::currentProcessId()) return;  // else made before fork(): the parent's pool has no thread here
    auto moved = std::make_shared<spdlog::async_logger>(logger->name(), logger->sinks().begin(), logger->sinks().end(), utility::processLocal<LogPool>().pool);
    moved->set_level(logger->level());
    moved->flush_on(logger->flush_level());
    logger = std::move(moved);
    loggerProcessId = utility::currentProcessId();
}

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
    pimpl->useProcessLogPool();

    onStart();
    running = true;
    thread = std::thread([this]() {
        struct CurrentNodeGuard {
            explicit CurrentNodeGuard(const ThreadedNode* node) {
                Impl::current() = node;
            }
            ~CurrentNodeGuard() {
                Impl::current() = nullptr;
            }
        } currentNodeGuard(this);
        try {
            run();
        } catch(const MessageQueue::QueueException& ex) {
            auto expStr = fmt::format("Node stopped with a queue exception: {}", ex.what());
            if(pimpl->logger) {
                pimpl->logger->trace(expStr);
            } else {
                logger::trace(expStr);
            }
            running = false;
        } catch(const std::exception& ex) {  // also covers pybind11::error_already_set from Python run()
            auto expStr = fmt::format("Node threw exception, stopping the node. Exception message: {}", ex.what());
            if(pimpl->logger) {
                pimpl->logger->error(expStr);
            } else {
                logger::error(expStr);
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
