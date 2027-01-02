#pragma once

#include <atomic>
#include <cstddef>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#include "depthai/pipeline/MessageQueue.hpp"

namespace dai {
namespace gate {

class WorkerScope {
   public:
    using CancelCallback = std::function<void()>;
    using ErrorCallback = std::function<void(const std::exception&)>;
    using QueueClosedCallback = std::function<void(const dai::MessageQueue::QueueException&)>;

    explicit WorkerScope(CancelCallback onCancel = {}, ErrorCallback onError = {}, QueueClosedCallback onQueueClosed = {})
        : onCancel(std::move(onCancel)), onError(std::move(onError)), onQueueClosed(std::move(onQueueClosed)) {}

    WorkerScope(const WorkerScope&) = delete;
    WorkerScope& operator=(const WorkerScope&) = delete;
    WorkerScope(WorkerScope&&) = delete;
    WorkerScope& operator=(WorkerScope&&) = delete;

    ~WorkerScope() {
        cancel();
        join();
    }

    template <typename Fn>
    void spawn(Fn&& fn) {
        try {
            std::lock_guard<std::mutex> lock(threadsMtx);
            if(isCancelled()) {
                return;
            }
            threads.emplace_back([this, task = std::forward<Fn>(fn)]() mutable {
                try {
                    task();
                } catch(const dai::MessageQueue::QueueException& e) {
                    cancel();
                    if(onQueueClosed) {
                        onQueueClosed(e);
                    }
                } catch(const std::exception& e) {
                    cancel();
                    if(onError) {
                        onError(e);
                    }
                }
                cancel();
            });
        } catch(const std::exception& e) {
            cancel();
            if(onError) {
                onError(e);
            }
            join();
            throw;
        }
    }

    void cancel() {
        if(!cancelled.exchange(true, std::memory_order_acq_rel) && onCancel) {
            onCancel();
        }
    }

    bool isCancelled() const noexcept {
        return cancelled.load(std::memory_order_acquire);
    }

    void join() {
        std::vector<std::thread> toJoin;
        {
            std::lock_guard<std::mutex> lock(threadsMtx);
            toJoin.swap(threads);
        }
        for(auto& thread : toJoin) {
            if(thread.joinable()) {
                thread.join();
            }
        }
    }

    std::size_t size() const {
        std::lock_guard<std::mutex> lock(threadsMtx);
        return threads.size();
    }

   private:
    CancelCallback onCancel;
    ErrorCallback onError;
    QueueClosedCallback onQueueClosed;
    std::atomic<bool> cancelled{false};
    mutable std::mutex threadsMtx;
    std::vector<std::thread> threads;
};

}  // namespace gate
}  // namespace dai
