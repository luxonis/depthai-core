#include "LogBindings.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <thread>
#include <vector>

#include "depthai/log/LogCallback.hpp"
#include "depthai/log/LogLevel.hpp"
#include "depthai/log/LogMessage.hpp"

namespace {

struct PythonLogCallback {
    py::function function;
    std::atomic<bool> removed{false};
};

class PythonLogDispatcher {  // Library threads only queue messages: one that waits for the GIL can deadlock with a Python thread that waits for it
   public:
    static constexpr size_t MAX_QUEUED = 10000;
    static constexpr std::chrono::seconds EXIT_DELIVERY_TIME{1};

    static PythonLogDispatcher& get() {
        return *instance();
    }

    std::shared_ptr<PythonLogCallback> makeCallback(py::function function) {
        return std::shared_ptr<PythonLogCallback>(new PythonLogCallback{std::move(function)}, [](PythonLogCallback* callback) { get().dispose(callback); });
    }

    void push(const std::shared_ptr<PythonLogCallback>& callback, dai::LogMessage message) {
        if(onDispatcherThread || callback->removed) return;
        std::unique_lock<std::mutex> l(mtx);
        if(stopping || queue.size() >= MAX_QUEUED) return;
        if(!thread.joinable()) thread = std::thread([this]() { run(); });
        queue.emplace_back(callback, std::move(message));
        wake.notify_one();
    }

    void registerCallback(int id, const std::shared_ptr<PythonLogCallback>& callback) {
        std::unique_lock<std::mutex> l(mtx);
        callbacks[id] = callback;
    }

    std::shared_ptr<PythonLogCallback> markRemoved(int id) {
        std::unique_lock<std::mutex> l(mtx);
        auto it = callbacks.find(id);
        if(it == callbacks.end()) return nullptr;
        auto callback = it->second.lock();
        if(callback) callback->removed = true;
        callbacks.erase(it);
        return callback;
    }

    void waitForCallEnd(const PythonLogCallback* callback) {
        if(onDispatcherThread) return;
        py::gil_scoped_release release;
        std::unique_lock<std::mutex> l(mtx);
        callEnded.wait(l, [&]() { return running != callback || stopping; });
    }

    void stop() {
        {
            std::unique_lock<std::mutex> l(mtx);
            stopping = true;
        }
        wake.notify_all();
        callEnded.notify_all();
        if(thread.joinable()) {
            py::gil_scoped_release release;
            thread.join();
        }
        std::deque<Item> pending;
        {
            std::unique_lock<std::mutex> l(mtx);
            pending.swap(queue);
        }
        auto deadline = std::chrono::steady_clock::now() + EXIT_DELIVERY_TIME;  // A slow callback must not hold the exit for long
        for(auto& item : pending) {
            if(std::chrono::steady_clock::now() > deadline) break;
            call(item);
        }
        pending.clear();
        freeGarbage();
    }

    void afterForkInChild() {
        auto* fresh = new PythonLogDispatcher();  // The old thread is gone but its condition variables still count it, so notify would block
        fresh->callbacks = std::move(callbacks);
        instance() = fresh;
    }

   private:
    using Item = std::pair<std::shared_ptr<PythonLogCallback>, dai::LogMessage>;

    static thread_local bool onDispatcherThread;

    static PythonLogDispatcher*& instance() {
        static auto* dispatcher = new PythonLogDispatcher();  // Never destroyed: library threads can log after static destruction
        return dispatcher;
    }

    std::mutex mtx;
    std::condition_variable wake;
    std::condition_variable callEnded;
    const PythonLogCallback* running = nullptr;
    std::deque<Item> queue;
    std::vector<PythonLogCallback*> garbage;
    std::map<int, std::weak_ptr<PythonLogCallback>> callbacks;
    std::atomic<bool> stopping{false};
    std::thread thread;

    void dispose(PythonLogCallback* callback) {
        if(!stopping && PyGILState_Check()) {
            delete callback;
            return;
        }
        std::unique_lock<std::mutex> l(mtx);
        if(stopping) {
            callback->function.release();  // The interpreter is exiting: leak the reference
            delete callback;
            return;
        }
        garbage.push_back(callback);
        wake.notify_one();
    }

    void freeGarbage() {
        std::vector<PythonLogCallback*> toFree;
        {
            std::unique_lock<std::mutex> l(mtx);
            toFree.swap(garbage);
        }
        for(auto* callback : toFree) delete callback;
    }

    void call(Item& item) {
        {
            std::unique_lock<std::mutex> l(mtx);
            if(item.first->removed) return;
            running = item.first.get();
        }
        try {
            item.first->function(std::move(item.second));
        } catch(py::error_already_set& e) {
            e.discard_as_unraisable("depthai log callback");
        } catch(...) {
        }
        {
            std::unique_lock<std::mutex> l(mtx);
            running = nullptr;
        }
        callEnded.notify_all();
    }

    void run() {
        onDispatcherThread = true;
        py::gil_scoped_acquire gil;
        while(true) {
            std::deque<Item> items;
            {
                py::gil_scoped_release release;
                std::unique_lock<std::mutex> l(mtx);
                wake.wait(l, [this]() { return stopping || !queue.empty() || !garbage.empty(); });
                if(stopping) return;
                items.swap(queue);
            }
            freeGarbage();
            for(auto it = items.begin(); it != items.end(); ++it) {
                if(stopping) {
                    std::unique_lock<std::mutex> l(mtx);
                    queue.insert(queue.begin(), std::make_move_iterator(it), std::make_move_iterator(items.end()));
                    break;
                }
                call(*it);
            }
            items.clear();
        }
    }
};

thread_local bool PythonLogDispatcher::onDispatcherThread = false;

}  // namespace

void LogBindings::bind(pybind11::module& m, void* pCallstack) {
    using namespace dai;

    py::enum_<LogLevel> logLevel(m, "LogLevel");
    py::class_<LogMessage> logMessage(m, "LogMessage", DOC(dai, LogMessage));

    Callstack* callstack = (Callstack*)pCallstack;
    auto cb = callstack->top();
    callstack->pop();
    cb(m, pCallstack);

    logLevel.value("TRACE", LogLevel::TRACE)
        .value("DEBUG", LogLevel::DEBUG)
        .value("INFO", LogLevel::INFO)
        .value("WARN", LogLevel::WARN)
        .value("ERR", LogLevel::ERR)
        .value("CRITICAL", LogLevel::CRITICAL)
        .value("OFF", LogLevel::OFF);

    logMessage.def_readwrite("nodeIdName", &LogMessage::nodeIdName)
        .def_readwrite("level", &LogMessage::level)
        .def_readwrite("time", &LogMessage::time)
        .def_readwrite("colorRangeStart", &LogMessage::colorRangeStart)
        .def_readwrite("colorRangeEnd", &LogMessage::colorRangeEnd)
        .def_readwrite("payload", &LogMessage::payload);

    m.def(
        "addLogCallback",
        [](py::function function) {
            auto& dispatcher = PythonLogDispatcher::get();
            auto callback = dispatcher.makeCallback(std::move(function));
            int id = addLogCallback([callback](LogMessage message) { PythonLogDispatcher::get().push(callback, std::move(message)); });
            dispatcher.registerCallback(id, callback);
            return id;
        },
        py::arg("callback"),
        DOC(dai, addLogCallback));
    m.def(
        "removeLogCallback",
        [](int callbackId) {
            auto& dispatcher = PythonLogDispatcher::get();
            auto callback = dispatcher.markRemoved(callbackId);
            bool removed = removeLogCallback(callbackId);
            if(callback) dispatcher.waitForCallEnd(callback.get());
            return removed;
        },
        py::arg("callbackId"),
        DOC(dai, removeLogCallback));

    py::module_::import("atexit").attr("register")(py::cpp_function([]() { PythonLogDispatcher::get().stop(); }));
    auto os = py::module_::import("os");
    if(py::hasattr(os, "register_at_fork")) {
        os.attr("register_at_fork")(py::arg("after_in_child") = py::cpp_function([]() { PythonLogDispatcher::get().afterForkInChild(); }));
    }
}
